//!
//! # Threads
//!
//! Kernel thread storage and bootstrap helpers used by the scheduler.
//!
//! The scheduler publishes records to the run queues after initializing their
//! stacks and trap frames. The exit path defers reclamation until the thread
//! has switched stacks. Counted lifetime tokens let other kernel code track
//! owners while the reaper revokes access to the underlying thread record.

use alloc::{boxed::Box, sync::Arc, vec::Vec};
use core::{
    mem::size_of,
    ptr::NonNull,
    sync::atomic::{AtomicI8, AtomicPtr, AtomicU8, AtomicU64, AtomicUsize, Ordering},
};

use crate::{
    arch,
    mem::{VirtAddr, VmSpace, kstack},
    proc::Process,
    sys::{smp::IrqSpinLock, sync::Mutex},
};
#[cfg(target_arch = "x86_64")]
use core::cell::UnsafeCell;

use super::sched::SchedulingState;
use bitflags::bitflags;
use intrusive_collections::{LinkedListLink, UnsafeRef, intrusive_adapter};

type TrapFrame = crate::arch::cpu::TrapFrame;

const KSTACK_SIZE: usize = kstack::STACK_SIZE;
const STACK_CANARY_WORDS: usize = 8;
const STACK_CANARY: u64 = 0xC0DE_CAFE_D15C_A11A;

/// Lowest nice value, granting the most CPU share.
pub(crate) const NICE_MIN: i8 = -20;

/// Highest nice value, granting the least CPU share.
pub(crate) const NICE_MAX: i8 = 19;

/// Scheduler class assigned to a kernel thread.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub(crate) enum ThreadClass {
    /// Interrupt handler thread with the highest scheduler priority.
    Ithread,

    /// Regular schedulable kernel work.
    Timeshare,

    /// Per-CPU idle loop.
    Idle,
}

/// High-level lifecycle state tracked by the scheduler.
#[repr(u8)]
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub(crate) enum ThreadState {
    /// Runnable and queued on a CPU run queue.
    Ready,

    /// Currently executing on a CPU.
    Running,

    /// Sleeping until an external event wakes it.
    Blocked,

    /// Special state for idle threads before first activation.
    Idle,

    /// Permanently terminated and no longer schedulable.
    Exited,
}

bitflags! {
    /// Scheduler-visible flags describing thread behavior.
    #[derive(Copy, Clone, Eq, PartialEq, Debug)]
    pub(crate) struct ThreadFlags: u32 {
        /// Marks a thread as the per-CPU idle task.
        const IDLE = 1 << 0;

        /// Excludes the thread from scheduler load accounting.
        const NOLOAD = 1 << 1;

        /// Prevents the thread from migrating to another CPU.
        const NO_MIGRATE = 1 << 3;
    }
}

/// Revocable lifetime token used by priority inheritance. Holding this token
/// retains metadata, not the exited thread's stack or process resources.
pub(crate) struct ThreadLifetime {
    thread: IrqSpinLock<*mut Thread>,
}

// SAFETY: all pointer access is scoped under `thread`. The reaper clears it
// under the same lock before freeing the TCB. Scheduler CPU locks protect state.
unsafe impl Send for ThreadLifetime {}
// SAFETY: the same scoped-access protocol applies to shared tokens.
unsafe impl Sync for ThreadLifetime {}

impl ThreadLifetime {
    fn new() -> Self {
        Self {
            thread: IrqSpinLock::new(core::ptr::null_mut()),
        }
    }

    /// The pointer is valid only during this closure. Do not hold CPU locks
    /// before entering: priority changes acquire the target CPU lock inside.
    pub(crate) fn with_live<R>(&self, action: impl FnOnce(*mut Thread) -> R) -> Option<R> {
        let thread = self.thread.lock();
        (!thread.is_null()).then(|| action(*thread))
    }
}

impl Drop for ThreadLifetime {
    fn drop(&mut self) {
        crate::sys::smp::assert_sleepable("thread lifetime retirement");
    }
}

// Keep one reference until all IRQ/parking-lock users have released theirs, so
// their Arc drops never perform the token's final allocation destruction.
static RETIRED_LIFETIMES: Mutex<Vec<Arc<ThreadLifetime>>> = Mutex::new(Vec::new());

/// Reclaims retired tokens after their final external users release them.
pub(crate) fn reap_thread_lifetimes() {
    RETIRED_LIFETIMES
        .lock()
        .retain(|token| Arc::strong_count(token) != 1);
}

/// Scheduler-owned kernel thread record and execution context.
pub(crate) struct Thread {
    /// Intrusive link used by per-priority run queues.
    pub(crate) runq_link: LinkedListLink,

    /// Intrusive link used by the scheduler reaper queue.
    pub(crate) reap_link: LinkedListLink,

    /// Intrusive link used by the global live-thread registry.
    pub(crate) all_link: LinkedListLink,

    /// Monotonic thread identifier assigned by the scheduler.
    pub(crate) id: usize,

    /// Stable, revocable identity for priority-inheritance references.
    pub(crate) lifetime: Arc<ThreadLifetime>,

    /// Scheduler class that determines queueing behavior.
    pub(crate) class: ThreadClass,

    /// Fixed scheduling properties assigned at thread creation.
    flags: ThreadFlags,

    /// Run-queue and accounting state accessed only by the scheduler.
    pub(super) scheduling: SchedulingState,

    /// Active priority, also sampled by waiters without the CPU lock.
    priority: AtomicU8,

    /// Debug ownership records protected by an IRQ spinlock.
    #[cfg(debug_assertions)]
    pub(crate) held_locks: IrqSpinLock<crate::sys::lockdep::HeldLocks>,

    /// Nice value in the traditional `[-20, 19]` range.
    ///
    /// This is published atomically because `setpriority` updates it from
    /// unrelated threads without taking the owning CPU's scheduler lock.
    nice: AtomicI8,

    /// CPU that currently owns the thread.
    ///
    /// Wake-affinity decisions read this before any scheduler lock is held, so
    /// it is published atomically.
    cpu: AtomicUsize,

    /// Allowed CPUs for user scheduling. `None` permits every online CPU.
    affinity: IrqSpinLock<Option<Arc<[u8]>>>,

    /// Last point where running-time and slice accounting was refreshed.
    ///
    /// Wake-affinity reads this without the owning CPU's scheduler lock.
    last_run_ns: AtomicU64,

    /// Backing allocation for the guarded kernel stack.
    stack: kstack::KernelStack,

    /// Initial top-of-stack address used for context setup.
    pub(crate) stack_top: VirtAddr,

    /// Saved trap frame restored when the thread is resumed.
    frame: AtomicPtr<TrapFrame>,

    #[cfg(target_arch = "x86_64")]
    fpu: UnsafeCell<crate::arch::cpu::FpuState>,

    /// Parking handshake shared between the scheduler and wait sites.
    park_state: AtomicU8,

    /// Atomically published lifecycle state used by cross-CPU wake/wait code.
    state_atomic: AtomicU8,

    /// Dynamic scheduler pin count used to keep short critical sections local.
    migration_pins: AtomicUsize,

    /// Monotonic sequence that tags the current blocking attempt.
    park_seq: AtomicU64,

    /// Heap-allocated entry closure that runs when the thread starts.
    task: IrqSpinLock<Option<Box<dyn KernelTask>>>,

    /// Process state shared by user threads.
    process: Option<Arc<Process>>,

    /// User address space activated while this thread runs.
    address_space: IrqSpinLock<Option<Arc<VmSpace>>>,

    /// Architecture user thread pointer or TLS base.
    thread_pointer: AtomicU64,

    /// Short debug name set by `pthread_setname_np`.
    name: IrqSpinLock<ThreadName>,
}

/// Fixed-capacity thread name, matching the 16-byte Linux `comm` limit that
/// `pthread_setname_np` callers already expect.
pub(crate) struct ThreadName {
    bytes: [u8; Self::CAPACITY],
    length: usize,
}

impl ThreadName {
    /// Maximum stored name length, excluding the terminator userspace adds.
    pub(crate) const CAPACITY: usize = 15;

    const fn new() -> Self {
        Self {
            bytes: [0; Self::CAPACITY],
            length: 0,
        }
    }

    fn set(&mut self, name: &[u8]) {
        self.length = name.len().min(Self::CAPACITY);
        self.bytes[..self.length].copy_from_slice(&name[..self.length]);
    }

    fn as_bytes(&self) -> &[u8] {
        &self.bytes[..self.length]
    }
}

// SAFETY: the scheduler owns the allocation and transfers execution between
// CPUs under the relevant CPU locks. The entry closure is Send and locked.
unsafe impl Send for Thread {}
// SAFETY: the scheduler accesses SchedulingState only under the owning CPU
// lock (both CPU locks during migration). The saved FPU image is accessed
// only by its executing CPU with IRQs masked, or before publication. Other
// shared data is immutable, atomic, or protected by a lock, including the
// intrusive links under their respective list locks.
unsafe impl Sync for Thread {}

// UnsafeRef keeps each intrusive link non-owning. The scheduler reclaims the
// allocation after all three lists and any scoped lifetime users release it.
intrusive_adapter!(pub(crate) ThreadAdapter = UnsafeRef<Thread>: Thread { runq_link: LinkedListLink });
intrusive_adapter!(pub(crate) ExitedThreadAdapter = UnsafeRef<Thread>: Thread { reap_link: LinkedListLink });
intrusive_adapter!(pub(crate) AllThreadAdapter = UnsafeRef<Thread>: Thread { all_link: LinkedListLink });

const PARK_STATE_IDLE: u8 = 0;
const PARK_STATE_WAITING: u8 = 1;
const PARK_STATE_PARKED: u8 = 2;

/// Outcome of consuming a particular scheduler park sequence.
#[derive(Copy, Clone, Eq, PartialEq, Debug)]
pub(crate) enum WakeResult {
    Stale,
    Pending,
    Parked,
}

/// Type-erased entry function owned by the initial frame of a kernel thread.
trait KernelTask: Send {
    /// Runs the owned entry closure and exits the current kernel thread.
    fn run(self: Box<Self>) -> !;
}

impl<F, R> KernelTask for F
where
    F: FnOnce() -> R + Send + 'static,
{
    fn run(self: Box<Self>) -> ! {
        let _ = (*self)();
        crate::sys::sched::exit_current()
    }
}

impl Thread {
    /// Publishes the lifecycle state under the owning scheduler lock.
    pub(super) fn publish_state(&self, state: ThreadState) {
        self.state_atomic.store(state as u8, Ordering::Release);
    }

    /// Returns the last scheduler lifecycle state published for this thread.
    pub(crate) fn observed_state(&self) -> ThreadState {
        match self.state_atomic.load(Ordering::Acquire) {
            x if x == ThreadState::Ready as u8 => ThreadState::Ready,
            x if x == ThreadState::Running as u8 => ThreadState::Running,
            x if x == ThreadState::Blocked as u8 => ThreadState::Blocked,
            x if x == ThreadState::Idle as u8 => ThreadState::Idle,
            x if x == ThreadState::Exited as u8 => ThreadState::Exited,
            value => panic!("thread: invalid published state {value}"),
        }
    }

    /// Returns whether this thread is currently linked into a run queue.
    pub(crate) fn is_runq_linked(&self) -> bool {
        self.runq_link.is_linked()
    }

    /// Returns whether this thread runs without a user process.
    pub(crate) fn is_kernel(&self) -> bool {
        self.process.is_none()
    }

    /// Returns whether this is a CPU's dedicated idle thread.
    pub(crate) fn is_idle(&self) -> bool {
        self.flags.contains(ThreadFlags::IDLE)
    }

    /// Returns whether this thread contributes to scheduler load.
    pub(crate) fn counts_towards_load(&self) -> bool {
        !self.flags.contains(ThreadFlags::NOLOAD)
    }

    /// Returns whether the thread may migrate to another CPU.
    pub(crate) fn can_migrate(&self) -> bool {
        !self.flags.contains(ThreadFlags::NO_MIGRATE)
            && self.migration_pins.load(Ordering::Acquire) == 0
    }

    /// Snapshots the explicit CPU mask, if one has been set.
    pub(super) fn affinity(&self) -> Option<Arc<[u8]>> {
        self.affinity.lock().clone()
    }

    /// Replaces the mask on an unpublished thread or under its CPU queue lock.
    /// Returns the old mask for the caller to drop outside the scheduler lock.
    pub(super) fn swap_affinity(&self, mask: Option<Arc<[u8]>>) -> Option<Arc<[u8]>> {
        core::mem::replace(&mut *self.affinity.lock(), mask)
    }

    /// Checks permission to run on a CPU independently of its online state.
    #[inline]
    pub(super) fn allows_cpu(&self, cpu_id: usize) -> bool {
        self.is_kernel()
            || self
                .affinity
                .lock()
                .as_deref()
                .is_none_or(|mask| super::sched::mask_contains(mask, cpu_id))
    }

    /// Returns the CPU that currently owns this thread.
    #[inline]
    pub(crate) fn cpu(&self) -> usize {
        self.cpu.load(Ordering::Relaxed)
    }

    /// Publishes the CPU that owns this thread.
    #[inline]
    pub(crate) fn set_cpu(&self, cpu_id: usize) {
        self.cpu.store(cpu_id, Ordering::Relaxed);
    }

    /// Returns the last time running-time accounting was refreshed.
    #[inline]
    pub(crate) fn last_run_ns(&self) -> u64 {
        self.last_run_ns.load(Ordering::Relaxed)
    }

    /// Publishes the last time running-time accounting was refreshed.
    #[inline]
    pub(crate) fn set_last_run_ns(&self, now_ns: u64) {
        self.last_run_ns.store(now_ns, Ordering::Relaxed);
    }

    /// Returns the thread's nice value.
    #[inline]
    pub(crate) fn nice(&self) -> i8 {
        self.nice.load(Ordering::Relaxed)
    }

    /// Updates the thread's nice value, clamped to the supported range.
    pub(crate) fn set_nice(&self, nice: i8) {
        self.nice
            .store(nice.clamp(NICE_MIN, NICE_MAX), Ordering::Relaxed);
    }

    /// Returns the thread's current user address space.
    pub(crate) fn address_space(&self) -> Option<Arc<VmSpace>> {
        self.address_space.lock().clone()
    }

    /// Returns the current user page-table root without cloning its owner.
    pub(crate) fn address_space_root(&self) -> Option<u64> {
        self.address_space
            .lock()
            .as_ref()
            .map(|space| space.pmap().root().as_u64())
    }

    /// Removes the user address-space owner during exited-thread reclamation.
    pub(crate) fn take_address_space(&self) -> Option<Arc<VmSpace>> {
        self.address_space.lock().take()
    }

    /// Returns the process associated with this thread.
    pub(crate) fn process(&self) -> Option<Arc<Process>> {
        self.process.clone()
    }

    /// Returns whether this thread belongs to process `pid`.
    ///
    /// This avoids cloning the `Arc`, which matters on paths that walk the
    /// live-thread registry with its spinlock held.
    pub(crate) fn belongs_to_process(&self, pid: usize) -> bool {
        self.process
            .as_ref()
            .is_some_and(|process| process.pid() == pid)
    }

    /// Replaces the thread's user address space and returns the previous one.
    pub(crate) fn replace_address_space(
        &self,
        space: Option<Arc<VmSpace>>,
    ) -> Option<Arc<VmSpace>> {
        core::mem::replace(&mut *self.address_space.lock(), space)
    }

    /// Returns the userspace thread pointer restored on resume.
    pub(crate) fn thread_pointer(&self) -> u64 {
        self.thread_pointer.load(Ordering::Acquire)
    }

    /// Changes the userspace thread pointer restored on resume.
    pub(crate) fn set_thread_pointer(&self, pointer: u64) {
        self.thread_pointer.store(pointer, Ordering::Release);
    }

    /// Records a short debug name for this thread, truncating if needed.
    pub(crate) fn set_name(&self, name: &[u8]) {
        self.name.lock().set(name);
    }

    /// Copies this thread's debug name into `sink` and returns its length.
    pub(crate) fn read_name(&self, sink: &mut [u8; ThreadName::CAPACITY]) -> usize {
        let name = self.name.lock();
        let bytes = name.as_bytes();
        sink[..bytes.len()].copy_from_slice(bytes);
        bytes.len()
    }

    /// Prevents the scheduler from migrating this thread until the matching
    /// unpin completes.
    pub(crate) fn pin_migration(&self) {
        self.migration_pins.fetch_add(1, Ordering::AcqRel);
    }

    /// Releases one dynamic migration pin.
    pub(crate) fn unpin_migration(&self) {
        let previous = self.migration_pins.fetch_sub(1, Ordering::AcqRel);
        assert!(previous != 0, "thread: migration pin underflow");
    }

    /// Returns the active priority, including priority inherited from waiters.
    #[inline]
    pub(super) fn priority(&self) -> u8 {
        self.priority.load(Ordering::Relaxed)
    }

    /// Publishes the active priority after a scheduler recalculation.
    #[inline]
    pub(super) fn set_priority(&self, priority: u8) {
        self.priority.store(priority, Ordering::Relaxed);
    }

    /// Marks the thread as running on `cpu_id` at `now_ns`.
    pub(super) fn mark_running(&self, cpu_id: usize, now_ns: u64) {
        self.publish_state(ThreadState::Running);
        self.set_cpu(cpu_id);
        self.set_last_run_ns(now_ns);
    }

    /// Publishes an intent to sleep before yielding to the scheduler.
    pub(crate) fn prepare_park(&self) -> u64 {
        let seq = self
            .park_seq
            .fetch_add(1, Ordering::Relaxed)
            .wrapping_add(1);
        self.park_state.store(PARK_STATE_WAITING, Ordering::Release);
        seq
    }

    /// Finalizes the park handshake if no wakeup raced with parking.
    pub(crate) fn mark_parked(&self, seq: u64) -> bool {
        if self.park_seq.load(Ordering::Acquire) != seq {
            return false;
        }

        self.park_state
            .compare_exchange(
                PARK_STATE_WAITING,
                PARK_STATE_PARKED,
                Ordering::AcqRel,
                Ordering::Acquire,
            )
            .is_ok()
    }

    /// Wakes a parked thread and reports whether it must be requeued.
    pub(crate) fn wake(&self, seq: u64) -> WakeResult {
        loop {
            let state = self.park_state.load(Ordering::Acquire);
            match state {
                PARK_STATE_WAITING => {
                    if self.park_seq.load(Ordering::Acquire) != seq {
                        return WakeResult::Stale;
                    }
                    if self
                        .park_state
                        .compare_exchange(
                            PARK_STATE_WAITING,
                            PARK_STATE_IDLE,
                            Ordering::AcqRel,
                            Ordering::Acquire,
                        )
                        .is_ok()
                    {
                        return WakeResult::Pending;
                    }
                }
                PARK_STATE_PARKED => {
                    if self.park_seq.load(Ordering::Acquire) != seq {
                        return WakeResult::Stale;
                    }
                    if self
                        .park_state
                        .compare_exchange(
                            PARK_STATE_PARKED,
                            PARK_STATE_IDLE,
                            Ordering::AcqRel,
                            Ordering::Acquire,
                        )
                        .is_ok()
                    {
                        return WakeResult::Parked;
                    }
                }
                _ => return WakeResult::Stale,
            }
        }
    }

    /// Loads the saved frame pointer. Access to the frame itself is CPU-local.
    pub(super) fn frame(&self) -> *mut TrapFrame {
        self.frame.load(Ordering::Relaxed)
    }

    /// Records a frame on the local thread's stack during trap return.
    pub(super) fn set_frame(&self, frame: *mut TrapFrame) {
        self.frame.store(frame, Ordering::Relaxed);
    }

    /// Saves this CPU's floating-point state into this thread's image.
    ///
    /// # Safety
    /// The thread must be unpublished or the local outgoing thread before it
    /// becomes eligible to run elsewhere. Shared images require IRQs masked.
    #[cfg(target_arch = "x86_64")]
    pub(super) unsafe fn save_fpu(&self) {
        // SAFETY: the caller excludes other accesses to this FPU image.
        unsafe { (&mut *self.fpu.get()).save() };
    }

    /// Restores this thread's floating-point state on its selected CPU.
    ///
    /// # Safety
    /// IRQs must be masked and this thread must be the local selection. Kernel
    /// code must not hold live floating-point registers across restoration.
    #[cfg(target_arch = "x86_64")]
    pub(super) unsafe fn restore_fpu(&self) {
        // SAFETY: the caller owns the local context and the image cannot be
        // modified until this CPU next saves it.
        unsafe { (&*self.fpu.get()).restore() };
    }

    /// Returns whether the saved trap frame pointer still resides in this
    /// thread's kernel stack allocation.
    pub(crate) fn has_valid_frame_ptr(&self) -> bool {
        let frame = self.frame() as usize as u64;
        let stack_top = self.stack_top.as_u64();
        let stack_base = stack_top.saturating_sub(KSTACK_SIZE as u64);

        frame >= stack_base && frame <= stack_top - size_of::<TrapFrame>() as u64
    }

    /// Checks the stack used by an architecture return path before it blocks.
    #[cfg(debug_assertions)]
    pub(crate) fn contains_stack_address(&self, address: usize) -> bool {
        let top = self.stack_top.as_u64();
        (top - KSTACK_SIZE as u64..top).contains(&(address as u64))
    }

    /// Returns whether the low-end stack canary is still intact.
    ///
    /// The guard page below every kernel stack is the primary overflow
    /// detector. This canary catches writes that skip past the guard.
    pub(crate) fn has_valid_stack_canary(&self) -> bool {
        let base = self.stack.base().as_u64() as *const u64;
        (0..STACK_CANARY_WORDS).all(|index| {
            // SAFETY: the first canary words are mapped stack memory owned by
            // this thread and are naturally aligned.
            unsafe { base.add(index).read_volatile() == STACK_CANARY }
        })
    }
}

/// Takes the one-shot task from the new thread and runs it.
extern "C" fn thread_entry(thread_ptr: usize) -> ! {
    crate::sys::sched::publish_deferred_exit();
    // SAFETY: the scheduler passes the leaked `Thread` pointer used to create
    // this initial frame and starts it exactly once.
    let thread = unsafe { &*(thread_ptr as *const Thread) };
    let task = thread
        .task
        .lock()
        .take()
        .expect("thread: missing task in thread entry");
    task.run()
}

/// Allocates a kernel thread, stack, and initial trap frame.
pub(crate) fn allocate_thread<F, R>(
    id: usize,
    cpu: usize,
    now_ns: u64,
    class: ThreadClass,
    priority: u8,
    flags: ThreadFlags,
    task: F,
) -> NonNull<Thread>
where
    F: FnOnce() -> R + Send + 'static,
{
    let thread = allocate_thread_record(
        id,
        cpu,
        now_ns,
        class,
        priority,
        flags,
        0,
        Some(Box::new(task)),
        None,
        None,
    );
    // SAFETY: the boxed record is live and has not been published.
    let record = unsafe { thread.as_ref() };
    // SAFETY: `frame` points inside the exclusively owned stack allocation and
    // is properly aligned for the architecture trap frame.
    unsafe {
        crate::arch::cpu::init_kernel_thread_frame(
            record.frame(),
            record.stack_top.as_u64(),
            thread_entry as *const () as usize,
            thread.as_ptr() as usize,
            0,
        );
    }
    thread
}

/// Selects the initial frame and whether to inherit the caller's CPU context.
pub(super) enum UserStart<'a> {
    /// Starts an initial process with a fresh user frame.
    Process { entry: u64, stack: u64 },
    /// Starts a new thread with a fresh frame and the caller's CPU context.
    Thread { entry: u64, stack: u64 },
    /// Copies a parent syscall frame to start the fork child.
    Fork(&'a TrapFrame),
}

impl UserStart<'_> {
    /// New threads and forked children inherit affinity and, on x86, FPU state.
    pub(super) fn inherits_context(&self) -> bool {
        !matches!(self, Self::Process { .. })
    }
}

/// Allocates a user thread and initializes its private frame.
pub(super) fn allocate_user_thread(
    id: usize,
    cpu: usize,
    now_ns: u64,
    priority: u8,
    process: Arc<Process>,
    start: UserStart<'_>,
    thread_pointer: u64,
) -> NonNull<Thread> {
    let address_space = process.address_space();
    let thread = allocate_thread_record(
        id,
        cpu,
        now_ns,
        ThreadClass::Timeshare,
        priority,
        ThreadFlags::empty(),
        process.nice(),
        None,
        Some(process),
        Some(address_space),
    );
    // SAFETY: the record and its stack frame are valid, private allocations.
    // If forking, the borrowed parent frame stays live throughout the copy.
    unsafe {
        let record = thread.as_ref();
        record.set_thread_pointer(thread_pointer);
        match start {
            UserStart::Process { entry, stack } | UserStart::Thread { entry, stack } => {
                crate::arch::cpu::init_user_thread_frame(record.frame(), entry, stack);
            }
            UserStart::Fork(parent) => {
                crate::arch::cpu::init_forked_user_thread_frame(record.frame(), parent);
            }
        }
        #[cfg(target_arch = "x86_64")]
        if start.inherits_context() {
            record.save_fpu();
        }
    }
    thread
}

/// Allocates a record and guarded stack before publishing a runnable thread.
#[allow(clippy::too_many_arguments)]
fn allocate_thread_record(
    id: usize,
    cpu: usize,
    now_ns: u64,
    class: ThreadClass,
    priority: u8,
    flags: ThreadFlags,
    nice: i8,
    task: Option<Box<dyn KernelTask>>,
    process: Option<Arc<Process>>,
    address_space: Option<Arc<VmSpace>>,
) -> NonNull<Thread> {
    let stack = kstack::allocate().expect("thread: out of kernel stack arena space");
    let stack_base = stack.base();
    let stack_top = stack.top();

    // SAFETY: the freshly mapped stack is exclusively owned here and the
    // canary words are naturally aligned within it.
    unsafe {
        let words = stack_base.as_u64() as *mut u64;
        for index in 0..STACK_CANARY_WORDS {
            words.add(index).write(STACK_CANARY);
        }
    }

    let frame_addr = stack_top.as_u64() - size_of::<TrapFrame>() as u64;
    let frame = frame_addr as *mut TrapFrame;
    let state = if flags.contains(ThreadFlags::IDLE) {
        ThreadState::Idle
    } else {
        ThreadState::Ready
    };
    let thread = Box::into_raw(Box::new(Thread {
        runq_link: LinkedListLink::new(),
        reap_link: LinkedListLink::new(),
        all_link: LinkedListLink::new(),
        id,
        lifetime: Arc::new(ThreadLifetime::new()),
        class,
        flags,
        scheduling: SchedulingState::new(priority, now_ns),
        priority: AtomicU8::new(priority),
        #[cfg(debug_assertions)]
        held_locks: IrqSpinLock::new(crate::sys::lockdep::HeldLocks::new()),
        nice: AtomicI8::new(nice.clamp(NICE_MIN, NICE_MAX)),
        cpu: AtomicUsize::new(cpu),
        affinity: IrqSpinLock::new(None),
        last_run_ns: AtomicU64::new(now_ns),
        stack,
        stack_top,
        frame: AtomicPtr::new(frame),
        #[cfg(target_arch = "x86_64")]
        fpu: UnsafeCell::new(crate::arch::cpu::FpuState::new()),
        park_state: AtomicU8::new(PARK_STATE_IDLE),
        state_atomic: AtomicU8::new(state as u8),
        migration_pins: AtomicUsize::new(0),
        park_seq: AtomicU64::new(0),
        task: IrqSpinLock::new(task),
        process,
        address_space: IrqSpinLock::new(address_space),
        thread_pointer: AtomicU64::new(0),
        name: IrqSpinLock::new(ThreadName::new()),
    }));
    // SAFETY: Box returns a non-null pointer to the new record.
    let thread = unsafe { NonNull::new_unchecked(thread) };
    // SAFETY: the record is live and has not been published.
    let lifetime = unsafe { &thread.as_ref().lifetime };
    *lifetime.thread.lock() = thread.as_ptr();
    thread
}

/// Reclaims a thread allocation after it has permanently exited.
///
/// # Safety
///
/// `thread` must point to a thread that is no longer runnable or executing on
/// any CPU.
pub(crate) unsafe fn free_thread(thread: *mut Thread) {
    // SAFETY: the reaper owns this TCB, and the immutable lifetime field is
    // accessed separately while scoped priority updates may still be finishing.
    let lifetime = unsafe { &(*thread).lifetime }.clone();
    // Join all in-flight scoped accesses before releasing the thread storage.
    *lifetime.thread.lock() = core::ptr::null_mut();
    // SAFETY: reaper ownership and token revocation now exclude all readers.
    drop(unsafe { Box::from_raw(thread) });
    if Arc::strong_count(&lifetime) != 1 {
        RETIRED_LIFETIMES.lock().push(lifetime);
    }
}

/// Default idle loop that halts until the next interrupt arrives.
pub(crate) extern "C" fn idle_task() -> ! {
    loop {
        crate::mem::policy::idle();
        arch::wfi();
    }
}
