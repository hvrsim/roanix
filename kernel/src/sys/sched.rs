//!
//! # Scheduler
//!
//! ULE-derived kernel scheduler with FreeBSD-compatible priority bands,
//! interactivity scoring, CPU decay, timeshare queue rotation, load-scaled
//! slices, preemption rules, wake affinity, and load balancing.
//!
//! The scheduler preserves Roanix-specific mechanisms where FreeBSD
//! infrastructure does not map directly: flat CPU topology, Rust-owned thread
//! records, intrusive per-CPU queues, and one-shot deadline multiplexing for
//! the 127 Hz scheduler statclock and sleep timers.
//!

use alloc::{boxed::Box, sync::Arc, vec::Vec};
use core::{
    array,
    cell::Cell,
    ptr::NonNull,
    sync::atomic::{AtomicBool, AtomicUsize, Ordering},
    time::Duration,
};

use intrusive_collections::{LinkedList, UnsafeRef};

use crate::{
    arch,
    mem::VmSpace,
    proc::Process,
    sys::{
        clock,
        event::Event,
        smp::{self, IrqSpinLock},
        sync::{Mutex, Once},
        thread::{
            AllThreadAdapter, ExitedThreadAdapter, Thread, ThreadAdapter, ThreadClass, ThreadFlags,
            ThreadName, ThreadState, UserStart, WakeResult, allocate_thread, allocate_user_thread,
            free_thread, idle_task,
        },
    },
};

type TrapFrame = crate::arch::cpu::TrapFrame;
type ThreadPtr = NonNull<Thread>;

/// Tests one logical CPU bit in a userspace affinity mask.
pub(super) fn mask_contains(mask: &[u8], cpu_id: usize) -> bool {
    mask.get(cpu_id / 8)
        .is_some_and(|byte| byte & (1 << (cpu_id % 8)) != 0)
}

const PRIO_MIN: i32 = -20;
const PRIO_MAX: i32 = 20;

const MAX_ITHD: u8 = 7;
const MIN_KERN: u8 = 40;
const MIN_TIMESHARE: u8 = 56;
const MAX_TIMESHARE: u8 = 223;
const MIN_IDLE: u8 = 224;
const MAX_IDLE: u8 = 255;

const PRI_TIMESHARE_RANGE: u32 = (MAX_TIMESHARE - MIN_TIMESHARE + 1) as u32;
const SCHED_PRI_NRESV: u32 = (((PRIO_MAX - PRIO_MIN) as u32) * 5) / 4;
const PRI_INTERACT_RANGE: u8 = ((PRI_TIMESHARE_RANGE - SCHED_PRI_NRESV) / 2) as u8;
const MIN_INTERACT: u8 = MIN_TIMESHARE;
const MAX_INTERACT: u8 = MIN_INTERACT + PRI_INTERACT_RANGE - 1;
const MIN_BATCH: u8 = MAX_INTERACT + 1;
const MAX_BATCH: u8 = MAX_TIMESHARE;

const SCHED_INTERACT_HALF: u32 = 50;
const SCHED_INTERACT_THRESH: u32 = 30;
const SCHED_TICK_SHIFT: u32 = 10;
const SCHED_CPU_DECAY_NUMER: u64 = 10;
const SCHED_CPU_DECAY_DENOM: u64 = 11;
const SCHED_CPU_DECAY_WINDOW_NS: u64 = 11_000_000_000;
const SCHED_SLP_RUN_MAX_NS: u64 = 5_000_000_000;
const SCHED_SLEEP_TICK_NS: u64 = 1_000_000;

const NSEC_PER_SEC: u64 = 1_000_000_000;
const SCHED_STAT_HZ: u64 = 127;
const SCHED_STAT_INTERVAL_NS: u64 = NSEC_PER_SEC / SCHED_STAT_HZ;
const SCHED_SLICE_DEFAULT_NS: u64 = SCHED_STAT_INTERVAL_NS;
const SCHED_SLICE_MIN_DIVISOR: u32 = 6;
const SCHED_BALANCE_INTERVAL_NS: u64 = NSEC_PER_SEC;
const SCHED_WAKE_AFFINITY_NS: u64 = 2_000_000;
const SCHED_STEAL_THRESHOLD: usize = 2;

/// Maximum threads examined per run-queue bucket when picking a migration
/// candidate. Steal selection runs with two CPU locks held, so the scan is
/// bounded rather than walking an arbitrarily long queue.
const RUNQ_CANDIDATE_SCAN: usize = 16;
/// Caps forced migration attempts during one trap return.
const AFFINITY_MIGRATION_BUDGET: usize = 16;

const PRI_BATCH_RANGE: usize = (MAX_BATCH - MIN_BATCH + 1) as usize;
const SCHED_PRI_CPU_RANGE: u32 = PRI_BATCH_RANGE as u32 - SCHED_PRI_NRESV;

const _: () = assert!(MAX_INTERACT == 114);
const _: () = assert!(MIN_BATCH == 115);
const _: () = assert!(PRI_BATCH_RANGE == 109);

static SCHEDULER: Once<Scheduler> = Once::new();
static ALL_THREADS: IrqSpinLock<Option<LinkedList<AllThreadAdapter>>> = IrqSpinLock::new(None);
static REAP_READY: Event = Event::new();

/// Publish the notification only after the enclosing CPU lock is released.
#[must_use]
struct ReapNotice;

impl Drop for ReapNotice {
    fn drop(&mut self) {
        REAP_READY.signal();
    }
}

/// How a runnable thread arrived and where to place it in its queue.
#[derive(Copy, Clone, Eq, PartialEq)]
enum EnqueueKind {
    Normal,
    Preempted,
}

/// Requests a scheduling decision or a local timer deadline update.
#[derive(Copy, Clone)]
enum CpuKick {
    Resched,
    Deadline,
}

impl EnqueueKind {
    fn push_front(self) -> bool {
        matches!(self, Self::Preempted)
    }

    fn uses_pick_cursor(self) -> bool {
        matches!(self, Self::Preempted)
    }
}

/// Boot-time tuning values shared by the per-CPU schedulers.
#[derive(Copy, Clone)]
struct SchedulerConfig {
    sched_slice_ns: u64,
    wake_affinity_ns: u64,
    /// Precomputed slice length per runnable-load level, avoiding a 64-bit
    /// division on the trap-return path.
    slice_by_load: [u64; SCHED_SLICE_MIN_DIVISOR as usize + 1],
}

impl SchedulerConfig {
    fn new() -> Self {
        let sched_slice_ns = SCHED_SLICE_DEFAULT_NS;
        let sched_slice_min_ns = (sched_slice_ns / u64::from(SCHED_SLICE_MIN_DIVISOR)).max(1);

        let slice_by_load = array::from_fn(|load| match load as u64 {
            0 | 1 => sched_slice_ns,
            load if load >= u64::from(SCHED_SLICE_MIN_DIVISOR) => sched_slice_min_ns,
            load => (sched_slice_ns / load).max(sched_slice_min_ns),
        });

        Self {
            sched_slice_ns,
            wake_affinity_ns: SCHED_WAKE_AFFINITY_NS,
            slice_by_load,
        }
    }

    #[inline]
    fn slice_for_load(&self, runnable_load: usize) -> u64 {
        self.slice_by_load[runnable_load.min(SCHED_SLICE_MIN_DIVISOR as usize)]
    }
}

/// Thread fields serialized by the owning CPU's scheduler lock.
///
/// Access during migration requires both CPU locks. Each cell supports nested
/// shared borrows, for example when a queue operation inspects the same thread
/// while its caller is updating accounting. Other subsystems use the thread's
/// separately synchronized fields.
pub(super) struct SchedulingState {
    base_priority: Cell<u8>,
    ithread_base_priority: u8,
    lent_priority: Cell<u8>,
    boost_count: Cell<u32>,
    rqindex: Cell<u8>,
    slice_ended: Cell<bool>,
    slice_ns: Cell<u64>,
    cpu_window_start_ns: Cell<u64>,
    cpu_last_update_ns: Cell<u64>,
    sleep_start_ns: Cell<u64>,
    slptime_ns: Cell<u64>,
    runtime_ns: Cell<u64>,
    cpu_estimate: Cell<u64>,
}

impl SchedulingState {
    /// Initializes the accounting window and queue priority before publication.
    pub(super) fn new(priority: u8, now_ns: u64) -> Self {
        Self {
            base_priority: Cell::new(priority),
            ithread_base_priority: priority,
            lent_priority: Cell::new(u8::MAX),
            boost_count: Cell::new(0),
            rqindex: Cell::new(priority),
            slice_ended: Cell::new(false),
            slice_ns: Cell::new(0),
            cpu_window_start_ns: Cell::new(now_ns),
            cpu_last_update_ns: Cell::new(now_ns),
            sleep_start_ns: Cell::new(0),
            slptime_ns: Cell::new(0),
            runtime_ns: Cell::new(0),
            cpu_estimate: Cell::new(0),
        }
    }

    /// Publishes the better of the computed and inherited priorities.
    fn refresh_priority(&self, thread: &Thread) {
        thread.set_priority(self.base_priority.get().min(self.lent_priority.get()));
    }
}

/// Intrusive list of exited records ready for reclamation.
struct ExitedThreads {
    list: LinkedList<ExitedThreadAdapter>,
}

// SAFETY: exited-thread lists are only accessed while holding their owning
// per-CPU scheduler lock.
unsafe impl Send for ExitedThreads {}

impl ExitedThreads {
    fn new() -> Self {
        Self {
            list: LinkedList::new(ExitedThreadAdapter::NEW),
        }
    }

    fn push(&mut self, thread: ThreadPtr) -> ReapNotice {
        // SAFETY: exited threads are scheduler-owned allocations that stay
        // live until the reaper frees them, and the reap link is unused.
        self.list
            .push_back(unsafe { UnsafeRef::from_raw(thread.as_ptr()) });
        ReapNotice
    }

    fn pop(&mut self) -> Option<ThreadPtr> {
        self.list.pop_front().map(linked_thread_ptr)
    }
}

/// Per-priority FIFO queues with a bitmap for finding occupied buckets.
struct RunQueue {
    len: usize,
    bits: [u64; 4],
    queues: [LinkedList<ThreadAdapter>; 256],
}

impl RunQueue {
    fn new() -> Self {
        Self {
            len: 0,
            bits: [0; 4],
            queues: array::from_fn(|_| LinkedList::new(ThreadAdapter::NEW)),
        }
    }

    /// Links a ready thread at the chosen end of its priority bucket.
    fn push(&mut self, bucket: u8, thread: ThreadPtr, push_front: bool) {
        let thread_ref = thread_ref(&thread);
        assert!(
            !thread_ref.is_runq_linked(),
            "sched: thread {} already linked before enqueue (state={:?} cpu={} rqindex={} priority={})",
            thread_ref.id,
            thread_ref.observed_state(),
            thread_ref.cpu(),
            thread_ref.scheduling.rqindex.get(),
            thread_ref.priority(),
        );
        let index = usize::from(bucket);
        self.bits[index / 64] |= 1u64 << (index % 64);
        // SAFETY: run-queue members are scheduler-owned allocations that stay
        // live until the reaper frees them, and this link is currently unused.
        let link = unsafe { UnsafeRef::from_raw(thread.as_ptr()) };
        if push_front {
            self.queues[index].push_front(link);
        } else {
            self.queues[index].push_back(link);
        }
        self.len += 1;
    }

    /// Unlinks a ready thread and reports whether the bucket became empty.
    fn remove(&mut self, bucket: u8, thread: ThreadPtr) -> bool {
        let index = usize::from(bucket);
        let thread_ref = thread_ref(&thread);
        assert!(
            thread_ref.is_runq_linked(),
            "sched: thread {} not linked before dequeue (state={:?} cpu={} rqindex={} priority={})",
            thread_ref.id,
            thread_ref.observed_state(),
            thread_ref.cpu(),
            thread_ref.scheduling.rqindex.get(),
            thread_ref.priority(),
        );
        // SAFETY: the run-queue link is known to be linked in this exact queue,
        // and the queue is exclusively borrowed.
        unsafe {
            let mut cursor = self.queues[index].cursor_mut_from_ptr(thread.as_ptr());
            let _ = cursor.remove();
        }
        self.len = self.len.saturating_sub(1);

        let empty = self.queues[index].is_empty();
        if empty {
            self.bits[index / 64] &= !(1u64 << (index % 64));
        }
        empty
    }

    fn first_in_range(&self, start: u8, end: u8) -> Option<ThreadPtr> {
        let bucket = self.first_occupied_bucket(start, end)?;
        self.queues[usize::from(bucket)]
            .front()
            .clone_pointer()
            .map(linked_thread_ptr)
    }

    /// Finds the first non-empty run-queue bucket with at most four bitmap
    /// probes instead of walking every priority.
    fn first_occupied_bucket(&self, start: u8, end: u8) -> Option<u8> {
        debug_assert!(start <= end);

        let first_word = usize::from(start) / 64;
        let last_word = usize::from(end) / 64;

        for word in first_word..=last_word {
            let mut occupied = self.bits[word];

            if word == first_word {
                occupied &= u64::MAX << (usize::from(start) % 64);
            }
            if word == last_word {
                let end_bit = usize::from(end) % 64;
                if end_bit != 63 {
                    occupied &= (1u64 << (end_bit + 1)) - 1;
                }
            }

            if occupied != 0 {
                let bucket = word * 64 + occupied.trailing_zeros() as usize;
                return Some(bucket as u8);
            }
        }

        None
    }

    /// Scans occupied buckets in priority order for the first thread accepted
    /// by `pred`.
    ///
    /// Only occupied buckets are visited, and each bucket's scan is bounded so
    /// one long queue cannot stall a caller holding two CPU locks.
    fn first_in_range_if<F>(&self, start: u8, end: u8, pred: F) -> Option<ThreadPtr>
    where
        F: FnMut(ThreadPtr) -> bool,
    {
        self.find_in_range(start, end, RUNQ_CANDIDATE_SCAN, pred)
    }

    /// Walks occupied buckets with a caller-supplied per-bucket scan limit.
    fn find_in_range<F>(&self, start: u8, end: u8, limit: usize, mut pred: F) -> Option<ThreadPtr>
    where
        F: FnMut(ThreadPtr) -> bool,
    {
        let mut cursor = start;
        loop {
            let bucket = self.first_occupied_bucket(cursor, end)?;

            let mut candidates = self.queues[usize::from(bucket)].front();
            for _ in 0..limit {
                let Some(pointer) = candidates.clone_pointer() else {
                    break;
                };
                let thread = linked_thread_ptr(pointer);
                if pred(thread) {
                    return Some(thread);
                }
                candidates.move_next();
            }

            cursor = bucket.checked_add(1)?;
            if cursor > end {
                return None;
            }
        }
    }

    fn first_timeshare(&self, pick_cursor: u8) -> Option<ThreadPtr> {
        let start = MIN_BATCH.saturating_add(pick_cursor);
        self.first_in_range(start, MAX_BATCH).or_else(|| {
            (pick_cursor != 0)
                .then(|| self.first_in_range(MIN_BATCH, start - 1))
                .flatten()
        })
    }

    /// Searches the circular timeshare range from the pick cursor.
    fn first_timeshare_if<F>(&self, pick_cursor: u8, mut pred: F) -> Option<ThreadPtr>
    where
        F: FnMut(ThreadPtr) -> bool,
    {
        let start = MIN_BATCH.saturating_add(pick_cursor);
        self.first_in_range_if(start, MAX_BATCH, &mut pred)
            .or_else(|| {
                (pick_cursor != 0)
                    .then(|| self.first_in_range_if(MIN_BATCH, start - 1, pred))
                    .flatten()
            })
    }

    fn has_runnable(&self) -> bool {
        self.len != 0
    }
}

/// Per-CPU scheduler state that remote CPUs read without taking the owning
/// CPU's lock.
///
/// Load surveys run on every wake and balance attempt. Publishing these
/// counters atomically keeps those surveys free of cross-CPU lock traffic.
/// The record lives in [`crate::sys::smp::CoreLocal`] so it is cache-line
/// separated from other CPUs' summaries.
#[repr(align(64))]
pub(crate) struct CpuSummary {
    load: AtomicUsize,
    online: AtomicBool,
}

impl CpuSummary {
    /// Creates an offline summary with no load.
    pub(crate) const fn new() -> Self {
        Self {
            load: AtomicUsize::new(0),
            online: AtomicBool::new(false),
        }
    }

    #[inline]
    fn load(&self) -> usize {
        self.load.load(Ordering::Relaxed)
    }

    #[inline]
    fn is_online(&self) -> bool {
        self.online.load(Ordering::Acquire)
    }
}

fn cpu_summary(cpu_id: usize) -> &'static CpuSummary {
    &smp::core_local(cpu_id)
        .unwrap_or_else(|| panic!("sched: missing core-local record for cpu{cpu_id}"))
        .sched_summary
}

/// Per-CPU queues, load accounting, and trap handoff state under one IRQ lock.
struct CpuState {
    id: usize,
    runq: RunQueue,
    current: Option<ThreadPtr>,
    idle: Option<ThreadPtr>,
    exited: ExitedThreads,
    deferred_exit: Option<ThreadPtr>,
    online: bool,
    load: usize,
    sysload: usize,
    ts_insert_cursor: u8,
    ts_pick_cursor: u8,
    ts_ticks: u64,
    next_statclock_ns: u64,
    // The thread this CPU is still unwinding off after selecting a
    // replacement. Remote CPUs must not migrate it until the trap return has
    // switched stacks, or two CPUs would execute the same kernel stack.
    unwinding: Option<ThreadPtr>,
    // Keep a timer armed until queued affinity changes have been processed.
    affinity_pending: bool,
    need_resched: bool,
    summary: &'static CpuSummary,
}

// SAFETY: each `CpuState` is only accessed through its per-CPU
// `IrqSpinLock`, including cross-CPU scheduler operations.
unsafe impl Send for CpuState {}

impl CpuState {
    fn new(cpu_id: usize) -> Self {
        let summary = cpu_summary(cpu_id);
        let online = cpu_id == 0;
        summary.online.store(online, Ordering::Release);
        Self {
            id: cpu_id,
            runq: RunQueue::new(),
            current: None,
            idle: None,
            exited: ExitedThreads::new(),
            deferred_exit: None,
            online,
            load: 0,
            sysload: 0,
            ts_insert_cursor: 0,
            ts_pick_cursor: 0,
            ts_ticks: 0,
            next_statclock_ns: 0,
            unwinding: None,
            affinity_pending: false,
            need_resched: false,
            summary,
        }
    }

    fn set_online(&mut self, online: bool) {
        self.online = online;
        self.summary.online.store(online, Ordering::Release);
    }

    #[inline]
    fn publish_load(&self) {
        self.summary.load.store(self.load, Ordering::Relaxed);
    }

    fn set_idle(&mut self, idle: ThreadPtr) {
        self.idle = Some(idle);
    }

    fn idle_thread(&self) -> ThreadPtr {
        self.idle.expect("sched: missing idle thread")
    }

    fn current_thread(&self) -> Option<ThreadPtr> {
        self.current
    }

    /// Checks whether newly queued work needs an earlier scheduler deadline.
    fn needs_deadline_refresh(&self, had_runnable: bool) -> bool {
        if had_runnable || self.need_resched {
            return false;
        }

        let Some(current) = self.current else {
            return false;
        };
        let current = thread_ref(&current);
        current.observed_state() == ThreadState::Running && !current.is_idle()
    }

    fn wake_kick(&self, reschedule: bool, had_runnable: bool) -> Option<(usize, CpuKick)> {
        if reschedule {
            Some((self.id, CpuKick::Resched))
        } else if self.needs_deadline_refresh(had_runnable) {
            Some((self.id, CpuKick::Deadline))
        } else {
            None
        }
    }

    fn is_immediately_available(&self) -> bool {
        !self.runq.has_runnable()
            && self
                .current
                .map(|thread| thread_ref(&thread).is_idle())
                .unwrap_or(true)
    }

    /// Picks the highest-ranked thread eligible to run on this CPU.
    fn best_runnable(&self) -> Option<ThreadPtr> {
        if self.affinity_pending {
            let eligible = |candidate: ThreadPtr| {
                let thread = thread_ref(&candidate);
                thread.allows_cpu(self.id) || !thread.can_migrate()
            };
            return self
                .runq
                .first_in_range_if(0, MAX_INTERACT, &eligible)
                .or_else(|| self.runq.first_timeshare_if(self.ts_pick_cursor, &eligible))
                .or_else(|| self.runq.first_in_range_if(MIN_IDLE, MAX_IDLE, eligible));
        }
        self.runq
            .first_in_range(0, MAX_INTERACT)
            .or_else(|| self.runq.first_timeshare(self.ts_pick_cursor))
            .or_else(|| self.runq.first_in_range(MIN_IDLE, MAX_IDLE))
    }

    /// Selects the local replacement and records the outgoing stack handoff.
    fn take_next_thread(&mut self, cpu_id: usize, now_ns: u64) -> ThreadPtr {
        let previous = self.current;
        let next = self.best_runnable().unwrap_or_else(|| self.idle_thread());
        if !thread_ref(&next).is_idle() {
            self.dequeue_thread(next);
        }

        thread_ref(&next).mark_running(cpu_id, now_ns);
        let previous_was_idle = previous
            .as_ref()
            .map(thread_ref)
            .is_none_or(Thread::is_idle);
        if thread_ref(&next).is_idle() {
            self.next_statclock_ns = 0;
        } else if previous_was_idle || self.next_statclock_ns == 0 {
            self.next_statclock_ns = now_ns.saturating_add(SCHED_STAT_INTERVAL_NS);
        }
        self.current = Some(next);
        self.unwinding = previous.filter(|previous| *previous != next);
        next
    }

    /// Removes a thread and advances the timeshare cursor if its bucket drained.
    fn dequeue_thread(&mut self, thread: ThreadPtr) {
        let bucket = thread_ref(&thread).scheduling.rqindex.get();
        let emptied = self.runq.remove(bucket, thread);
        if (MIN_BATCH..=MAX_BATCH).contains(&bucket)
            && emptied
            && self.ts_pick_cursor + MIN_BATCH == bucket
        {
            self.advance_pick_cursor(true);
        }
    }

    /// Requeues a thread already accounted for in this CPU's load.
    fn enqueue_existing(&mut self, pointer: ThreadPtr, kind: EnqueueKind) {
        let thread = thread_ref(&pointer);
        if thread.is_runq_linked() {
            assert_eq!(
                thread.observed_state(),
                ThreadState::Ready,
                "sched: linked thread {} in unexpected state {:?}",
                thread.id,
                thread.observed_state(),
            );
            return;
        }
        let bucket = self.queue_bucket(thread.priority(), kind);
        thread.publish_state(ThreadState::Ready);
        thread.scheduling.rqindex.set(bucket);
        self.runq.push(bucket, pointer, kind.push_front());
        self.affinity_pending |= !thread.allows_cpu(self.id);
    }

    fn adopt_thread(&mut self, thread: ThreadPtr, kind: EnqueueKind) {
        self.enqueue_existing(thread, kind);
        if thread_ref(&thread).counts_towards_load() {
            self.load += 1;
            self.sysload += 1;
            self.publish_load();
        }
    }

    fn release_thread(&mut self, thread: &Thread) {
        if thread.counts_towards_load() {
            self.load = self.load.saturating_sub(1);
            self.sysload = self.sysload.saturating_sub(1);
            self.publish_load();
        }
    }

    /// Records higher-priority work and reports whether it needs an immediate kick.
    fn consider_preemption(&mut self, priority: u8, remote: bool) -> bool {
        let Some(current) = self.current else {
            return false;
        };
        let current_priority = thread_ref(&current).priority();
        if priority >= current_priority {
            return false;
        }

        self.need_resched = true;
        should_preempt(priority, current_priority, remote)
    }

    /// Also permits an immediate kick for a waking interactive peer at equal priority.
    fn consider_wakeup_preemption(
        &mut self,
        thread: &Thread,
        latency_sensitive: bool,
        remote: bool,
    ) -> bool {
        if self.consider_preemption(thread.priority(), remote) {
            return true;
        }
        if !latency_sensitive {
            return false;
        }

        let Some(current) = self.current else {
            return false;
        };
        let current = thread_ref(&current);
        if thread.priority() != current.priority()
            || thread.priority() > MAX_INTERACT
            || thread.class != ThreadClass::Timeshare
            || current.class != ThreadClass::Timeshare
            || current.observed_state() != ThreadState::Running
        {
            return false;
        }

        self.need_resched = true;
        true
    }

    /// Maps batch priorities into the rotating timeshare buckets.
    fn queue_bucket(&self, priority: u8, kind: EnqueueKind) -> u8 {
        if !(MIN_BATCH..=MAX_BATCH).contains(&priority) {
            return priority;
        }

        let mut index = if kind.uses_pick_cursor() {
            usize::from(self.ts_pick_cursor)
        } else {
            usize::from(priority - MIN_BATCH) + usize::from(self.ts_insert_cursor)
        } % PRI_BATCH_RANGE;

        if self.ts_pick_cursor != self.ts_insert_cursor && index == usize::from(self.ts_pick_cursor)
        {
            index = (index + PRI_BATCH_RANGE - 1) % PRI_BATCH_RANGE;
        }

        MIN_BATCH + index as u8
    }

    /// Skips empty timeshare buckets before the insertion cursor.
    fn advance_pick_cursor(&mut self, mut emptied_current: bool) {
        while self.ts_pick_cursor != self.ts_insert_cursor {
            if emptied_current {
                emptied_current = false;
            } else if self
                .runq
                .first_in_range(
                    MIN_BATCH + self.ts_pick_cursor,
                    MIN_BATCH + self.ts_pick_cursor,
                )
                .is_some()
            {
                break;
            }

            self.ts_pick_cursor = ((usize::from(self.ts_pick_cursor) + 1) % PRI_BATCH_RANGE) as u8;
        }
    }

    /// Rotates the insertion cursor once the previous epoch has drained.
    fn advance_timeshare_epoch(&mut self, ticks: u64) {
        if ticks == 0 || self.ts_insert_cursor != self.ts_pick_cursor {
            return;
        }

        let total_ticks = self.ts_ticks.saturating_add(ticks);
        let advance = ticks.saturating_mul(2).saturating_sub(total_ticks / 4);
        self.ts_insert_cursor = ((usize::from(self.ts_insert_cursor)
            + (advance as usize % PRI_BATCH_RANGE))
            % PRI_BATCH_RANGE) as u8;
        self.ts_ticks = total_ticks % 4;
        self.advance_pick_cursor(false);
    }

    /// Counts elapsed statclock ticks and advances the next deadline.
    fn advance_statclock(&mut self, now_ns: u64) -> u64 {
        if self.next_statclock_ns == 0 || now_ns < self.next_statclock_ns {
            return 0;
        }

        let ticks = now_ns
            .saturating_sub(self.next_statclock_ns)
            .saturating_div(SCHED_STAT_INTERVAL_NS)
            .saturating_add(1);
        self.next_statclock_ns = self
            .next_statclock_ns
            .saturating_add(ticks.saturating_mul(SCHED_STAT_INTERVAL_NS));
        ticks
    }

    fn quantum_for(&self, thread: &Thread, config: &SchedulerConfig) -> u64 {
        if thread.class != ThreadClass::Timeshare {
            return config.sched_slice_ns;
        }

        let runnable_load = self.sysload.saturating_sub(1);
        config.slice_for_load(runnable_load)
    }

    fn can_move_queued(&self, candidate: ThreadPtr) -> bool {
        // The outgoing thread can be on a run queue before it has switched
        // stacks. The next trap on its owner CPU completes that handoff.
        self.current != Some(candidate)
            && self.unwinding != Some(candidate)
            && thread_ref(&candidate).can_migrate()
    }

    fn affinity_candidate(&self, dst_cpu: Option<usize>) -> Option<ThreadPtr> {
        self.runq
            .find_in_range(0, MAX_IDLE, usize::MAX, |candidate| {
                let thread = thread_ref(&candidate);
                self.can_move_queued(candidate)
                    && !thread.allows_cpu(self.id)
                    && dst_cpu.is_none_or(|cpu| thread.allows_cpu(cpu))
            })
    }

    fn steal_candidate(&self, dst_cpu: usize) -> Option<ThreadPtr> {
        let can_steal = |candidate: ThreadPtr| {
            self.can_move_queued(candidate) && thread_ref(&candidate).allows_cpu(dst_cpu)
        };

        self.runq
            .first_in_range_if(0, MAX_INTERACT, &can_steal)
            .or_else(|| self.runq.first_timeshare_if(self.ts_pick_cursor, can_steal))
    }
}

/// Scheduler state embedded in a CPU's permanent core-local record.
pub(crate) struct PerCpuScheduler {
    state: IrqSpinLock<CpuState>,
}

impl PerCpuScheduler {
    fn new(cpu_id: usize) -> Self {
        Self {
            state: IrqSpinLock::new(CpuState::new(cpu_id)),
        }
    }
}

/// Global scheduler configuration, thread IDs, and per-CPU queue references.
struct Scheduler {
    cpu_count: usize,
    next_kernel_tid: AtomicUsize,
    config: SchedulerConfig,
    /// Direct per-CPU scheduler pointers.
    ///
    /// Resolving these through the SMP registry costs a linear scan plus two
    /// `Once` probes, which the trap-return and wake paths cannot afford.
    cpus: Box<[&'static PerCpuScheduler]>,
    retired_address_spaces: Mutex<Vec<(u64, Arc<VmSpace>)>>,
}

impl Scheduler {
    fn new(cpu_count: usize) -> Self {
        for cpu_id in 0..cpu_count {
            smp::core_local(cpu_id)
                .unwrap_or_else(|| panic!("sched: missing core-local record for cpu{cpu_id}"))
                .scheduler
                .call_once(|| PerCpuScheduler::new(cpu_id));
        }

        let cpus = (0..cpu_count)
            .map(|cpu_id| {
                smp::core_local(cpu_id)
                    .and_then(|core| core.scheduler.get())
                    .unwrap_or_else(|| panic!("sched: cpu{cpu_id} scheduler not initialized"))
            })
            .collect::<Vec<_>>()
            .into_boxed_slice();

        Self {
            cpu_count,
            // Kernel thread IDs sit above the positive userspace ID range.
            next_kernel_tid: AtomicUsize::new(i32::MAX as usize + 1),
            config: SchedulerConfig::new(),
            cpus,
            retired_address_spaces: Mutex::new(Vec::new()),
        }
    }

    /// Creates the initial scheduler threads before CPUs begin dispatch.
    fn bootstrap<F, R>(&self, init_task: F)
    where
        F: FnOnce() -> R + Send + 'static,
    {
        for cpu_id in 0..self.cpu_count {
            let idle = self.alloc_thread(
                cpu_id,
                ThreadClass::Idle,
                MAX_IDLE,
                ThreadFlags::IDLE | ThreadFlags::NOLOAD | ThreadFlags::NO_MIGRATE,
                || idle_task(),
            );
            let mut cpu = self.cpu(cpu_id).lock();
            cpu.set_idle(idle);
        }

        let init = self.alloc_thread(
            0,
            ThreadClass::Timeshare,
            MIN_INTERACT,
            ThreadFlags::NOLOAD | ThreadFlags::NO_MIGRATE,
            init_task,
        );
        self.cpu(0).lock().adopt_thread(init, EnqueueKind::Normal);

        let maint = self.alloc_thread(
            0,
            ThreadClass::Timeshare,
            MIN_INTERACT,
            ThreadFlags::NOLOAD | ThreadFlags::NO_MIGRATE,
            maintenance_thread,
        );
        self.cpu(0).lock().adopt_thread(maint, EnqueueKind::Normal);
    }

    #[inline]
    fn cpu(&self, cpu_id: usize) -> &'static IrqSpinLock<CpuState> {
        &self.cpu_local(cpu_id).state
    }

    #[inline]
    fn cpu_local(&self, cpu_id: usize) -> &'static PerCpuScheduler {
        self.cpus[cpu_id]
    }

    #[inline]
    fn summary(&self, cpu_id: usize) -> &'static CpuSummary {
        cpu_summary(cpu_id)
    }

    /// Locks two CPU scheduler states in ascending logical CPU order.
    ///
    /// All cross-CPU scheduler operations must use this helper so they share
    /// one deadlock-prevention rule.
    fn with_cpu_pair<R>(
        &self,
        left_id: usize,
        right_id: usize,
        f: impl FnOnce(&mut CpuState, &mut CpuState) -> R,
    ) -> R {
        assert_ne!(left_id, right_id, "sched: duplicate cpu lock request");

        if left_id < right_id {
            let mut left = self.cpu(left_id).lock();
            let mut right = self.cpu(right_id).lock();
            f(&mut left, &mut right)
        } else {
            let mut right = self.cpu(right_id).lock();
            let mut left = self.cpu(left_id).lock();
            f(&mut left, &mut right)
        }
    }

    /// Assigns a thread ID and builds the stack and initial kernel frame.
    fn alloc_thread<F, R>(
        &self,
        cpu_id: usize,
        class: ThreadClass,
        priority: u8,
        flags: ThreadFlags,
        task: F,
    ) -> ThreadPtr
    where
        F: FnOnce() -> R + Send + 'static,
    {
        let tid = self.next_kernel_tid.fetch_add(1, Ordering::Relaxed);
        allocate_thread(
            tid,
            cpu_id,
            clock::monotonic_ns(),
            class,
            priority,
            flags,
            task,
        )
    }

    /// Queues ordinary kernel work on a selected CPU.
    fn spawn<F, R>(&self, task: F) -> usize
    where
        F: FnOnce() -> R + Send + 'static,
    {
        self.spawn_on(
            self.pick_spawn_cpu(None),
            ThreadClass::Timeshare,
            MIN_INTERACT,
            task,
        )
    }

    /// Queues an interrupt service thread at its assigned priority.
    fn spawn_ithread<F, R>(&self, task: F, arg: u64, priority: u8) -> usize
    where
        F: FnOnce(u64) -> R + Send + 'static,
    {
        assert!(
            priority <= MAX_ITHD,
            "sched: ithread priority {priority} exceeds {MAX_ITHD}"
        );
        self.spawn_on(
            self.pick_spawn_cpu(None),
            ThreadClass::Ithread,
            priority,
            move || task(arg),
        )
    }

    fn spawn_on<F, R>(&self, cpu_id: usize, class: ThreadClass, priority: u8, task: F) -> usize
    where
        F: FnOnce() -> R + Send + 'static,
    {
        let thread = self.alloc_thread(cpu_id, class, priority, ThreadFlags::empty(), task);
        self.enqueue_new_thread(thread)
    }

    /// Builds a user thread and inherits affinity for thread creation and fork.
    fn spawn_user(
        &self,
        process: Arc<Process>,
        start: UserStart<'_>,
        tid: usize,
        thread_pointer: u64,
    ) -> usize {
        let affinity = if start.inherits_context() {
            self.current_user_affinity()
        } else {
            None
        };
        let cpu_id = self.pick_spawn_cpu(affinity.as_deref());
        process.register_thread(tid);
        let thread = allocate_user_thread(
            tid,
            cpu_id,
            clock::monotonic_ns(),
            MIN_INTERACT,
            process,
            start,
            thread_pointer,
        );
        thread_ref(&thread).swap_affinity(affinity);
        self.enqueue_new_thread(thread)
    }

    fn current_user_affinity(&self) -> Option<Arc<[u8]>> {
        let _preempt = smp::disable_preemption();
        let cpu = self.cpu(arch::thiscpu().id).lock();
        cpu.current_thread()
            .and_then(|thread| thread_ref(&thread).affinity())
    }

    /// Publishes an initialized thread and makes it eligible to run.
    fn enqueue_new_thread(&self, thread: ThreadPtr) -> usize {
        register_thread(thread);

        let tid = thread_ref(&thread).id;
        let target_cpu = thread_ref(&thread).cpu();
        let current_cpu = arch::thiscpu_opt().map(|cpu| cpu.id);

        let kick = {
            let mut cpu = self.cpu(target_cpu).lock();
            let had_runnable = cpu.runq.has_runnable();
            cpu.adopt_thread(thread, EnqueueKind::Normal);
            let priority = thread_ref(&thread).priority();
            let should_kick = cpu.consider_preemption(priority, current_cpu != Some(target_cpu));
            if !cpu.online {
                None
            } else if should_kick || cpu.affinity_pending {
                Some((target_cpu, CpuKick::Resched))
            } else if cpu.needs_deadline_refresh(had_runnable) {
                Some((target_cpu, CpuKick::Deadline))
            } else {
                None
            }
        };
        if let Some((kick_cpu, kind)) = kick {
            self.kick_cpu(kick_cpu, current_cpu, kind);
        }
        tid
    }

    /// Chooses an allowed online CPU, favoring the caller's CPU at similar load.
    fn pick_spawn_cpu(&self, affinity: Option<&[u8]>) -> usize {
        if self.cpu_count == 1 {
            return 0;
        }

        let preferred = arch::thiscpu_opt().map(|cpu| cpu.id).unwrap_or(0);
        let mut best_id = 0usize;
        let mut best_load = usize::MAX;
        let mut preferred_load = usize::MAX;

        for cpu_id in 0..self.cpu_count {
            let summary = self.summary(cpu_id);
            if !summary.is_online() || affinity.is_some_and(|mask| !mask_contains(mask, cpu_id)) {
                continue;
            }
            let load = summary.load();

            if cpu_id == preferred {
                preferred_load = load;
            }
            if load < best_load {
                best_load = load;
                best_id = cpu_id;
            }
        }

        if preferred_load != usize::MAX && preferred_load <= best_load.saturating_add(1) {
            preferred
        } else {
            best_id
        }
    }

    /// Selects a destination using migration pins, affinity, and current load.
    fn wake_target_cpu(&self, thread: &Thread, wake_cpu: Option<usize>, now_ns: u64) -> usize {
        let owner_cpu = thread.cpu();
        if self.cpu_count == 1 {
            return owner_cpu;
        }
        if !thread.can_migrate() && smp::is_online(owner_cpu) {
            return owner_cpu;
        }

        if thread.class == ThreadClass::Ithread
            && let Some(cpu_id) = wake_cpu
            && smp::is_online(cpu_id)
        {
            return cpu_id;
        }

        let affine = now_ns.saturating_sub(thread.last_run_ns()) <= self.config.wake_affinity_ns;
        if affine
            && thread.allows_cpu(owner_cpu)
            && self.summary(owner_cpu).is_online()
            && self
                .cpu(owner_cpu)
                .try_lock()
                .is_some_and(|cpu| cpu.is_immediately_available())
        {
            return owner_cpu;
        }

        let mut best_id = owner_cpu;
        let mut best_load = usize::MAX;
        let mut wake_load = usize::MAX;

        for cpu_id in 0..self.cpu_count {
            let summary = self.summary(cpu_id);
            if !summary.is_online() || !thread.allows_cpu(cpu_id) {
                continue;
            }
            let load = summary.load();
            if Some(cpu_id) == wake_cpu {
                wake_load = load;
            }
            if load < best_load {
                best_load = load;
                best_id = cpu_id;
            }
        }

        if let Some(cpu_id) = wake_cpu
            && smp::is_online(cpu_id)
            && wake_load != usize::MAX
            && wake_load <= best_load.saturating_add(1)
        {
            return cpu_id;
        }

        best_id
    }

    /// Accounts elapsed runtime and updates the running thread's scheduling state.
    fn account_current(&self, cpu: &mut CpuState, now_ns: u64) {
        let Some(current_ptr) = cpu.current_thread() else {
            return;
        };
        let stat_ticks = cpu.advance_statclock(now_ns);
        cpu.advance_timeshare_epoch(stat_ticks);

        let current = thread_ref(&current_ptr);
        let scheduling = &current.scheduling;
        let state = current.observed_state();
        let elapsed_ns = now_ns.saturating_sub(current.last_run_ns());

        if !current.is_idle() && state != ThreadState::Exited {
            current.set_last_run_ns(now_ns);
            scheduling
                .slice_ns
                .set(scheduling.slice_ns.get().saturating_add(elapsed_ns));

            if current.class == ThreadClass::Timeshare {
                self.pctcpu_update(current, now_ns, true);

                if stat_ticks != 0 {
                    scheduling.runtime_ns.set(
                        scheduling
                            .runtime_ns
                            .get()
                            .saturating_add(stat_ticks.saturating_mul(SCHED_STAT_INTERVAL_NS)),
                    );
                    if state == ThreadState::Running {
                        self.interact_update(current);
                        self.priority_update(current);
                    }
                }
            }
        }

        if state != ThreadState::Running {
            return;
        }

        if current.is_idle() {
            if cpu.runq.has_runnable() {
                cpu.need_resched = true;
            }
            return;
        }

        if scheduling.slice_ns.get() >= cpu.quantum_for(current, &self.config) {
            scheduling.slice_ns.set(0);
            if !cpu.runq.has_runnable() {
                scheduling.slice_ended.set(false);
                return;
            }
            scheduling.slice_ended.set(true);
            if current.class == ThreadClass::Ithread {
                let demoted = scheduling.base_priority.get().saturating_add(1);
                if demoted < MAX_ITHD {
                    scheduling.base_priority.set(demoted);
                    scheduling.refresh_priority(current);
                }
            }
            cpu.need_resched = true;
            return;
        }

        if let Some(best) = cpu.best_runnable()
            && should_preempt(thread_ref(&best).priority(), current.priority(), false)
        {
            cpu.need_resched = true;
        }
    }

    /// Computes the next local timer deadline from already-locked CPU state.
    fn deadline_for(&self, cpu: &CpuState, now_ns: u64) -> u64 {
        if cpu.affinity_pending {
            return now_ns.max(1);
        }
        let Some(current_ptr) = cpu.current_thread() else {
            return 0;
        };
        let current = thread_ref(&current_ptr);

        if cpu.need_resched || current.observed_state() != ThreadState::Running || current.is_idle()
        {
            return 0;
        }

        let quantum_ns = cpu.quantum_for(current, &self.config);
        let statclock_deadline = if cpu.next_statclock_ns == 0 {
            now_ns.saturating_add(SCHED_STAT_INTERVAL_NS)
        } else {
            cpu.next_statclock_ns
        };
        clock::scheduler_deadline(
            now_ns,
            current.last_run_ns(),
            current.scheduling.slice_ns.get(),
            quantum_ns,
            statclock_deadline,
        )
    }

    fn current_deadline(&self, cpu_id: usize, now_ns: u64) -> u64 {
        let cpu = self.cpu(cpu_id).lock();
        self.deadline_for(&cpu, now_ns)
    }

    /// Accounts for the trap and selects the frame to resume on this CPU.
    fn trap_return(&self, cpu_id: usize, frame: &mut TrapFrame) -> *mut TrapFrame {
        let mut _reap = None;
        smp::drain_ipi_queue();
        let now_ns = clock::monotonic_ns();

        // One acquisition covers deferred-exit publication, accounting, the
        // switch decision, and the replacement pick. This lock is taken on
        // every trap, so extra round trips are expensive.
        let (resume_frame, deadline_ns, try_switch_steal, try_idle_pull) = {
            let mut cpu = self.cpu(cpu_id).lock();
            if cpu.affinity_pending {
                // The previous switch has committed by the time this trap runs.
                cpu.unwinding = None;
                drop(cpu);
                self.relocate_affinity(cpu_id);
                cpu = self.cpu(cpu_id).lock();
            }
            if let Some(thread) = cpu.deferred_exit.take() {
                _reap = Some(cpu.exited.push(thread));
            }

            let Some(current_ptr) = cpu.current_thread() else {
                cpu.unwinding = None;
                return frame;
            };
            let current = thread_ref(&current_ptr);
            debug_assert!(
                current.has_valid_stack_canary(),
                "sched: thread {} stack canary corrupted on cpu{}",
                current.id,
                cpu_id,
            );
            current.set_frame(frame);
            self.account_current(&mut cpu, now_ns);

            let state = current.observed_state();
            let should_switch = state != ThreadState::Running
                || cpu.need_resched
                || (!current.allows_cpu(cpu_id) && current.can_migrate())
                || (current.is_idle() && cpu.runq.has_runnable());
            let preempt_disabled = arch::thiscpu().preempt_depth.load(Ordering::Relaxed) != 0;
            if preempt_disabled && should_switch {
                assert_eq!(
                    state,
                    ThreadState::Running,
                    "sched: blocked with preemption disabled"
                );
                arch::thiscpu()
                    .preempt_pending
                    .store(true, Ordering::Relaxed);
            }
            if !should_switch || preempt_disabled {
                cpu.unwinding = None;
                let idle_pull = !preempt_disabled && current.is_idle() && !cpu.runq.has_runnable();
                let deadline_ns = self.deadline_for(&cpu, now_ns);
                (Some(frame as *mut TrapFrame), deadline_ns, false, idle_pull)
            } else {
                cpu.need_resched = false;

                // Save before publishing the outgoing thread for migration.
                #[cfg(target_arch = "x86_64")]
                // SAFETY: IRQs are masked and the local outgoing thread is
                // still protected by its CPU lock.
                unsafe {
                    current.save_fpu();
                }

                if state == ThreadState::Running && !current.is_idle() {
                    let kind = if current.scheduling.slice_ended.replace(false) {
                        EnqueueKind::Normal
                    } else {
                        EnqueueKind::Preempted
                    };
                    cpu.enqueue_existing(current_ptr, kind);
                } else if state == ThreadState::Blocked {
                    cpu.release_thread(current);
                }

                let steal = !cpu.runq.has_runnable();
                // More work is queued locally: finish the switch under this
                // same lock instead of dropping it to look elsewhere.
                if !steal {
                    let next = cpu.take_next_thread(cpu_id, now_ns);
                    let next_frame = thread_ref(&next).frame();
                    let deadline_ns = self.deadline_for(&cpu, now_ns);
                    drop(cpu);
                    self.activate_current(next);
                    clock::set_scheduler_deadline(deadline_ns);
                    // This CPU still has a backlog, so hand some of it to an
                    // idle CPU rather than waiting for the periodic rebalance.
                    self.kick_idle_cpu(cpu_id);
                    return next_frame;
                }

                // Mark the CPU as mid-switch so a remote steal cannot take the
                // outgoing thread while this CPU drops the lock to look for
                // work elsewhere.
                cpu.unwinding = Some(current_ptr);
                (None, 0, true, false)
            }
        };

        if let Some(frame) = resume_frame {
            if try_idle_pull && self.try_idle_pull(cpu_id) {
                let (next, deadline_ns) = self.pick_next_locked(cpu_id, now_ns);
                self.activate_current(next);
                clock::set_scheduler_deadline(deadline_ns);
                return thread_ref(&next).frame();
            }
            clock::set_scheduler_deadline(deadline_ns);
            return frame;
        }

        if try_switch_steal {
            let _ = self.try_switch_steal(cpu_id);
        }

        let (next, deadline_ns) = self.pick_next_locked(cpu_id, now_ns);
        let next_frame = thread_ref(&next).frame();
        self.activate_current(next);
        clock::set_scheduler_deadline(deadline_ns);
        next_frame
    }

    /// Nudges one idle CPU when this CPU has surplus runnable work.
    ///
    /// An idle CPU stops its local timer, so without a kick it would sit
    /// waiting for a device interrupt or the next periodic rebalance while
    /// this CPU has a backlog.
    fn kick_idle_cpu(&self, from_cpu: usize) {
        if self.cpu_count == 1 || self.summary(from_cpu).load() < SCHED_STEAL_THRESHOLD {
            return;
        }

        for cpu_id in 0..self.cpu_count {
            if cpu_id == from_cpu {
                continue;
            }
            let summary = self.summary(cpu_id);
            if summary.is_online() && summary.load() == 0 {
                self.kick_cpu(cpu_id, Some(from_cpu), CpuKick::Resched);
                return;
            }
        }
    }

    /// Starts the local scheduler and enters its first selected frame.
    fn start_current_cpu(&self) -> ! {
        arch::irqset(false);
        clock::start_cpu();

        let cpu_id = arch::thiscpu().id;
        self.cpu(cpu_id).lock().set_online(true);

        let _ = self.try_idle_pull(cpu_id);
        let now_ns = clock::monotonic_ns();
        let (next, deadline_ns) = self.pick_next_locked(cpu_id, now_ns);
        self.activate_current(next);
        clock::set_scheduler_deadline(deadline_ns);
        smp::mark_current_online();

        // SAFETY: `next` is a live scheduler-owned thread with a validated
        // frame and this path never returns after transferring control.
        unsafe {
            crate::arch::cpu::start_first_thread(thread_ref(&next).frame());
        }
    }

    /// Marks the current thread exited and switches away from its stack.
    fn exit_current(&self) -> ! {
        arch::irqset(false);
        let cpu_id = arch::thiscpu().id;

        {
            let mut _reap = None;
            let mut cpu = self.cpu(cpu_id).lock();
            if let Some(thread) = cpu.deferred_exit.take() {
                _reap = Some(cpu.exited.push(thread));
            }

            let current = cpu
                .current_thread()
                .expect("sched: no current thread to exit");
            let current_thread = thread_ref(&current);
            assert!(!current_thread.is_idle(), "sched: idle thread exited");

            current_thread.publish_state(ThreadState::Exited);
            cpu.release_thread(current_thread);
            assert!(
                cpu.deferred_exit.replace(current).is_none(),
                "sched: deferred exit slot already occupied"
            );
            cpu.current = None;
            cpu.need_resched = false;
        }

        let _ = self.try_idle_pull(cpu_id);
        let now_ns = clock::monotonic_ns();
        let (next, deadline_ns) = self.pick_next_locked(cpu_id, now_ns);
        self.activate_current(next);
        clock::set_scheduler_deadline(deadline_ns);

        // SAFETY: `next` is a live scheduler-owned thread with a validated
        // frame and this path never returns after transferring control.
        unsafe {
            crate::arch::cpu::start_first_thread(thread_ref(&next).frame());
        }
    }

    /// Picks the next thread and computes its deadline under one lock.
    fn pick_next_locked(&self, cpu_id: usize, now_ns: u64) -> (ThreadPtr, u64) {
        let mut cpu = self.cpu(cpu_id).lock();
        let next = cpu.take_next_thread(cpu_id, now_ns);
        let deadline_ns = self.deadline_for(&cpu, now_ns);
        (next, deadline_ns)
    }

    /// Commits to a park sequence while holding the owning CPU lock.
    fn park_current(&self, thread: *mut Thread, seq: u64) {
        let thread_ptr = NonNull::new(thread).expect("sched: park received null thread");
        // Selecting the run queue and marking its current thread blocked
        // must be one non-preemptible operation, just like taking its lock.
        arch::irqset(false);
        let cpu_id = arch::thiscpu().id;
        let parked = {
            let mut cpu = self.cpu(cpu_id).lock();
            let current = cpu
                .current_thread()
                .expect("sched: no current thread to park");
            assert_eq!(
                current,
                thread_ptr,
                "sched: thread {} attempted to park on cpu{} while current thread is {}",
                thread_ref(&thread_ptr).id,
                cpu_id,
                thread_ref(&current).id,
            );

            let current_thread = thread_ref(&thread_ptr);
            assert!(!current_thread.is_idle(), "sched: idle thread cannot sleep");

            if current_thread.mark_parked(seq) {
                current_thread
                    .scheduling
                    .sleep_start_ns
                    .set(clock::monotonic_ns());
                current_thread.publish_state(ThreadState::Blocked);
                cpu.need_resched = true;
                true
            } else {
                false
            }
        };

        // Even a wake that wins before parking must release the CPU lock
        // before enabling interrupts: trap return acquires that same lock.
        arch::irqset(true);
        if !parked {
            return;
        }

        // A local reschedule request is asynchronous on some platforms. Spin
        // until the scheduler has resumed this thread.
        //
        // RISC-V still must not use `wfi` in this wait loop: the reschedule or
        // wake interrupt can be delivered and cleared before the wait
        // instruction executes, leaving the thread asleep forever with
        // `observed_state == Running`. The spin is intentionally short-lived:
        // `arch::reschedule()` should trap immediately and switch this blocked
        // thread off-CPU instead of burning the full sleep interval.
        arch::reschedule();
        while thread_ref(&thread_ptr).observed_state() != ThreadState::Running {
            core::hint::spin_loop();
        }
    }

    /// Requests a reschedule or deadline refresh after releasing scheduler locks.
    fn kick_cpu(&self, cpu_id: usize, current_cpu: Option<usize>, kind: CpuKick) {
        if current_cpu == Some(cpu_id) {
            if smp::in_interrupt_context() {
                return;
            }

            if matches!(kind, CpuKick::Deadline) {
                clock::set_scheduler_deadline(self.current_deadline(cpu_id, clock::monotonic_ns()));
                return;
            }

            if arch::irqstate() {
                arch::reschedule();
            } else {
                clock::set_scheduler_deadline(clock::monotonic_ns());
            }
            return;
        }

        // A remote deadline refresh only needs the target to re-arm its local
        // timer. A full reschedule would preempt the running thread
        // for no reason.
        let callback = match kind {
            CpuKick::Resched => request_reschedule_ipi as fn(),
            CpuKick::Deadline => request_deadline_refresh_ipi as fn(),
        };
        let _ = smp::send_ipi(callback, smp::IpiTarget::Single(cpu_id));
    }

    /// Consumes a matching wake and requeues a thread that had already parked.
    fn wake_thread(&self, thread: *mut Thread, seq: u64) -> bool {
        let pointer = NonNull::new(thread).expect("sched: wake received null thread");
        // The scheduler keeps the waking thread live until its park is consumed.
        let thread = thread_ref(&pointer);
        match thread.wake(seq) {
            WakeResult::Stale => return false,
            WakeResult::Pending => return true,
            WakeResult::Parked => {}
        }

        let now_ns = clock::monotonic_ns();
        let waker = arch::thiscpu_opt().map(|cpu| cpu.id);
        let owner_cpu = thread.cpu();
        let target_cpu = self.wake_target_cpu(thread, waker, now_ns);

        let kick = if owner_cpu == target_cpu {
            self.place_woken(
                &mut self.cpu(owner_cpu).lock(),
                None,
                pointer,
                now_ns,
                waker,
            )
        } else {
            self.with_cpu_pair(owner_cpu, target_cpu, |owner, target| {
                self.place_woken(owner, Some(target), pointer, now_ns, waker)
            })
        };
        if let Some((cpu, kind)) = kick {
            self.kick_cpu(cpu, waker, kind);
        }
        true
    }

    /// Places a reawakened thread while holding its owner and candidate CPU locks.
    fn place_woken(
        &self,
        owner: &mut CpuState,
        target: Option<&mut CpuState>,
        pointer: ThreadPtr,
        now_ns: u64,
        waker: Option<usize>,
    ) -> Option<(usize, CpuKick)> {
        let thread = thread_ref(&pointer);
        assert_eq!(
            thread.observed_state(),
            ThreadState::Blocked,
            "sched: attempted to wake a non-blocked thread"
        );
        let had_owner_runnable = owner.runq.has_runnable();
        if thread.is_runq_linked() {
            owner.dequeue_thread(pointer);
        }
        let latency_sensitive = self.finish_wakeup(thread, now_ns);
        let attempted_migration = target.is_some();

        // A thread can be marked blocked before it switches off its stack.
        // If the switch has not begun, restore it as the owner's current task.
        if owner.current_thread() == Some(pointer) && owner.unwinding != Some(pointer) {
            let remote = waker != Some(owner.id);
            thread.mark_running(owner.id, now_ns);
            owner.need_resched = false;
            let preempt = owner.best_runnable().is_some_and(|best| {
                owner.consider_preemption(thread_ref(&best).priority(), remote)
            });
            // A remote wake may need to break the owner out of park_current.
            let reschedule = preempt || remote || (!attempted_migration && owner.affinity_pending);
            return owner.wake_kick(reschedule, !attempted_migration && had_owner_runnable);
        }

        // A thread in the outgoing stack handoff must stay on its owner.
        // Recheck affinity under both locks in case it changed during wakeup.
        let target =
            target.filter(|cpu| owner.unwinding != Some(pointer) && thread.allows_cpu(cpu.id));
        let moved = target.is_some();
        let cpu = target.unwrap_or(owner);
        let had_runnable = if attempted_migration {
            cpu.runq.has_runnable()
        } else {
            had_owner_runnable
        };
        let remote = waker != Some(cpu.id);
        if moved {
            thread.set_cpu(cpu.id);
        }
        cpu.adopt_thread(pointer, EnqueueKind::Normal);
        let preempt = cpu.consider_wakeup_preemption(thread, latency_sensitive, remote);
        let reschedule =
            preempt || (!moved && (cpu.affinity_pending || (attempted_migration && remote)));
        cpu.wake_kick(reschedule, had_runnable)
    }

    /// Steals work into an idle CPU if it is still available under both locks.
    fn try_idle_pull(&self, dst_cpu: usize) -> bool {
        if self.cpu_count == 1 {
            return false;
        }

        let dst_load = {
            let dst = self.cpu(dst_cpu).lock();
            if !dst.online || !dst.is_immediately_available() {
                return false;
            }
            dst.load
        };

        self.pick_steal_source(dst_cpu, dst_load.max(SCHED_STEAL_THRESHOLD))
            .map(|src_cpu| self.transfer_candidate(src_cpu, dst_cpu, true))
            .unwrap_or(false)
    }

    /// Looks for remote work when a switching CPU has no local replacement.
    fn try_switch_steal(&self, dst_cpu: usize) -> bool {
        if self.cpu_count == 1 {
            return false;
        }

        let dst_load = {
            let dst = self.cpu(dst_cpu).lock();
            if !dst.online || dst.runq.has_runnable() {
                return false;
            }
            dst.load
        };

        self.pick_steal_source(dst_cpu, dst_load.max(SCHED_STEAL_THRESHOLD))
            .map(|src_cpu| self.transfer_candidate(src_cpu, dst_cpu, false))
            .unwrap_or(false)
    }

    /// Finds the busiest online CPU that meets the source load threshold.
    fn pick_steal_source(&self, dst_cpu: usize, min_load: usize) -> Option<usize> {
        let mut source_cpu = None;
        let mut source_load = min_load.saturating_sub(1);

        for cpu_id in 0..self.cpu_count {
            if cpu_id == dst_cpu {
                continue;
            }

            let summary = self.summary(cpu_id);
            if !summary.is_online() {
                continue;
            }
            let load = summary.load();
            if load < min_load || load <= source_load {
                continue;
            }

            source_cpu = Some(cpu_id);
            source_load = load;
        }

        source_cpu
    }

    /// Moves runnable threads whose masks exclude their owning CPU.
    fn relocate_affinity(&self, src_cpu: usize) {
        for _ in 0..AFFINITY_MIGRATION_BUDGET {
            let dst_cpu = {
                let mut src = self.cpu(src_cpu).lock();
                let Some(candidate) = src.affinity_candidate(None) else {
                    src.affinity_pending = false;
                    return;
                };
                let thread = thread_ref(&candidate);
                (0..self.cpu_count)
                    .filter(|&id| self.summary(id).is_online() && thread.allows_cpu(id))
                    .min_by_key(|&id| self.summary(id).load())
                    .expect("sched: affinity mask lost all online CPUs")
            };

            // Resolve the candidate again with both CPUs locked. The mask or
            // run queue could have changed while acquiring the destination.
            let kick = self.with_cpu_pair(src_cpu, dst_cpu, |src, dst| {
                let candidate = src.affinity_candidate(Some(dst_cpu))?;
                Self::move_queued(src, dst, candidate, true)
            });
            if let Some(kind) = kick {
                self.kick_cpu(dst_cpu, Some(src_cpu), kind);
            }
        }
        // Leave the pending flag set so the local timer retries after the trap.
    }

    /// Transfers a ready thread and its load accounting with both CPU locks held.
    fn move_queued(
        src: &mut CpuState,
        dst: &mut CpuState,
        candidate: ThreadPtr,
        remote: bool,
    ) -> Option<CpuKick> {
        let thread = thread_ref(&candidate);
        let had_runnable = dst.runq.has_runnable();
        src.dequeue_thread(candidate);
        src.release_thread(thread);
        thread.set_cpu(dst.id);
        dst.adopt_thread(candidate, EnqueueKind::Normal);
        if dst.consider_preemption(thread.priority(), remote) {
            Some(CpuKick::Resched)
        } else if dst.needs_deadline_refresh(had_runnable) {
            Some(CpuKick::Deadline)
        } else {
            None
        }
    }

    /// Moves a queued, migratable thread while both CPU locks are held.
    fn transfer_candidate(&self, src_cpu: usize, dst_cpu: usize, require_idle_dst: bool) -> bool {
        let current_cpu = arch::thiscpu_opt().map(|cpu| cpu.id);
        let mut kick = None;

        let moved = self.with_cpu_pair(src_cpu, dst_cpu, |src, dst| {
            if !src.online || !dst.online || src.load <= dst.load + 1 {
                return false;
            }
            if require_idle_dst && !dst.is_immediately_available() {
                return false;
            }

            let Some(candidate) = src.steal_candidate(dst_cpu) else {
                return false;
            };

            kick = Self::move_queued(src, dst, candidate, current_cpu != Some(dst_cpu));
            true
        });

        if let Some(kind) = kick {
            self.kick_cpu(dst_cpu, current_cpu, kind);
        }
        moved
    }

    /// Moves one runnable thread when the busiest and idlest CPUs are imbalanced.
    fn rebalance_once(&self) -> bool {
        if self.cpu_count == 1 {
            return false;
        }

        let mut busiest_cpu = None;
        let mut busiest_load = 0usize;
        let mut idlest_cpu = None;
        let mut idlest_load = usize::MAX;

        for cpu_id in 0..self.cpu_count {
            let summary = self.summary(cpu_id);
            if !summary.is_online() {
                continue;
            }
            let load = summary.load();

            if load > busiest_load {
                busiest_load = load;
                busiest_cpu = Some(cpu_id);
            }
            if load < idlest_load {
                idlest_load = load;
                idlest_cpu = Some(cpu_id);
            }
        }

        let (Some(src_cpu), Some(dst_cpu)) = (busiest_cpu, idlest_cpu) else {
            return false;
        };
        if src_cpu == dst_cpu || busiest_load <= idlest_load + 1 {
            return false;
        }

        self.transfer_candidate(src_cpu, dst_cpu, false)
    }

    /// Closes the sleep interval and refreshes the thread's scheduling priority.
    fn finish_wakeup(&self, thread: &Thread, now_ns: u64) -> bool {
        let scheduling = &thread.scheduling;
        scheduling.slice_ns.set(0);
        scheduling.slice_ended.set(false);
        let sleep_start_ns = scheduling.sleep_start_ns.replace(0);

        if thread.class == ThreadClass::Ithread {
            scheduling
                .base_priority
                .set(scheduling.ithread_base_priority);
            scheduling.refresh_priority(thread);
            return false;
        }
        if thread.class != ThreadClass::Timeshare {
            return false;
        }

        if sleep_start_ns == 0 {
            return false;
        }
        let slept_ns = now_ns.saturating_sub(sleep_start_ns);
        if slept_ns >= SCHED_SLEEP_TICK_NS {
            scheduling
                .slptime_ns
                .set(scheduling.slptime_ns.get().saturating_add(slept_ns));
            self.interact_update(thread);
            self.pctcpu_update(thread, now_ns, false);
            self.priority_update(thread);
        }
        slept_ns >= SCHED_SLEEP_TICK_NS && thread.priority() <= MAX_INTERACT
    }

    /// Publishes the selected thread and installs its architecture context.
    fn activate_current(&self, pointer: ThreadPtr) {
        let thread = thread_ref(&pointer);
        assert!(
            thread.has_valid_frame_ptr(),
            "sched: thread {} has invalid frame pointer {:p}",
            thread.id,
            thread.frame()
        );
        assert!(
            thread.has_valid_stack_canary(),
            "sched: thread {} stack canary corrupted before activate on cpu{}",
            thread.id,
            arch::thiscpu().id,
        );

        // SAFETY: activation runs on the local scheduler path with interrupts
        // disabled, giving exclusive access to mutable core-local fields.
        let cpu = unsafe { arch::thiscpu_mut() };
        cpu.kernel_stack = thread.stack_top.as_u64();
        cpu.user_stack = 0;
        cpu.current_thread = thread.id;
        cpu.current_thread_pointer
            .store(pointer.as_ptr() as usize, Ordering::Release);
        crate::arch::cpu::set_kernel_stack(thread.stack_top.as_u64());
        if thread.is_idle() {
            // A tickless idle CPU must not retain a user root indefinitely.
            // Otherwise every thread that sleeps leaves another target for
            // synchronous user shootdowns and delays address-space teardown.
            crate::mem::activate_kernel_space();
        } else {
            crate::mem::activate_thread_space(thread.address_space());
        }
        // SAFETY: the frame belongs to `thread`, was validated above, and is
        // exclusively prepared on the local scheduler path.
        unsafe {
            crate::arch::cpu::prepare_thread_frame(thread.frame(), thread.thread_pointer());
            #[cfg(target_arch = "x86_64")]
            thread.restore_fpu();
        }
    }

    /// Computes a thread's ULE interactivity score in `0..=100`.
    ///
    /// Mirrors FreeBSD's `sched_interact_score`. The first branch is the
    /// upstream fast path: with the default threshold below the half point, a
    /// thread that has run at least as long as it slept can never score below
    /// the threshold, so the exact value is not worth computing. Since both
    /// constants are fixed here, that makes the remaining branches
    /// unreachable today. They keep the threshold tunable.
    fn interact_score(&self, thread: &Thread) -> u64 {
        let half = u64::from(SCHED_INTERACT_HALF);
        let runtime = thread.scheduling.runtime_ns.get();
        let sleep = thread.scheduling.slptime_ns.get();

        if SCHED_INTERACT_THRESH <= SCHED_INTERACT_HALF && runtime >= sleep {
            return half;
        }

        if runtime > sleep {
            let div = (runtime / half).max(1);
            return half + half.saturating_sub(sleep / div);
        }

        if sleep > runtime {
            let div = (sleep / half).max(1);
            return runtime / div;
        }

        if runtime != 0 { half } else { 0 }
    }

    /// Combines interactivity, usage, and nice values into a timeshare base priority.
    fn priority_update(&self, thread: &Thread) {
        if thread.class != ThreadClass::Timeshare {
            return;
        }

        let nice = thread.nice();
        let scheduling = &thread.scheduling;
        let score = (self.interact_score(thread) as i64 + i64::from(nice)).max(0) as u64;
        let priority = if score < u64::from(SCHED_INTERACT_THRESH) {
            MIN_INTERACT
                + (((MAX_INTERACT - MIN_INTERACT + 1) as u64 * score)
                    / u64::from(SCHED_INTERACT_THRESH)) as u8
        } else {
            let len = window_length_ns(thread);
            let cpu_pri_off =
                ((((SCHED_PRI_CPU_RANGE - 1) as u64 * scheduling.cpu_estimate.get()) + len / 2)
                    / len
                    + (1u64 << SCHED_TICK_SHIFT) / 2)
                    >> SCHED_TICK_SHIFT;
            let nice_off = (((i32::from(nice) - PRIO_MIN) as u32) * 5) / 4;
            (MIN_BATCH as u32 + cpu_pri_off.min((SCHED_PRI_CPU_RANGE - 1) as u64) as u32 + nice_off)
                .min(MAX_BATCH as u32) as u8
        };

        scheduling.base_priority.set(priority);
        scheduling.refresh_priority(thread);
    }

    /// Decays accumulated sleep and runtime for the interactivity score.
    fn interact_update(&self, thread: &Thread) {
        let scheduling = &thread.scheduling;
        let runtime = scheduling.runtime_ns.get();
        let sleep = scheduling.slptime_ns.get();
        let total = runtime.saturating_add(sleep);
        if total < SCHED_SLP_RUN_MAX_NS {
            return;
        }

        if total > SCHED_SLP_RUN_MAX_NS * 2 {
            if runtime > sleep {
                scheduling.runtime_ns.set(SCHED_SLP_RUN_MAX_NS);
                scheduling.slptime_ns.set(1);
            } else {
                scheduling.slptime_ns.set(SCHED_SLP_RUN_MAX_NS);
                scheduling.runtime_ns.set(1);
            }
            return;
        }

        if total > (SCHED_SLP_RUN_MAX_NS / 5) * 6 {
            scheduling.runtime_ns.set(runtime / 2);
            scheduling.slptime_ns.set(sleep / 2);
            return;
        }

        scheduling.runtime_ns.set((runtime / 5) * 4);
        scheduling.slptime_ns.set((sleep / 5) * 4);
    }

    /// Updates the decayed CPU usage estimate for a running or sleeping interval.
    fn pctcpu_update(&self, thread: &Thread, now_ns: u64, running: bool) {
        let scheduling = &thread.scheduling;
        let t_max = SCHED_CPU_DECAY_WINDOW_NS;
        let t_tgt = (t_max * SCHED_CPU_DECAY_NUMER) / SCHED_CPU_DECAY_DENOM;
        let elapsed_ns = now_ns.saturating_sub(scheduling.cpu_last_update_ns.get());

        if elapsed_ns >= t_tgt {
            scheduling.cpu_estimate.set(if running {
                t_tgt.saturating_mul(1u64 << SCHED_TICK_SHIFT)
            } else {
                0
            });
            scheduling
                .cpu_window_start_ns
                .set(now_ns.saturating_sub(t_tgt));
            scheduling.cpu_last_update_ns.set(now_ns);
            return;
        }

        if now_ns.saturating_sub(scheduling.cpu_window_start_ns.get()) >= t_max {
            // Scale the estimate into the new window with a single widened
            // multiply so the running total does not lose a division's worth
            // of precision every time the window slides.
            let len = u128::from(window_length_ns(thread));
            let scaled = (u128::from(scheduling.cpu_estimate.get())
                * u128::from(t_tgt.saturating_sub(elapsed_ns)))
                / len;
            scheduling
                .cpu_estimate
                .set(scaled.min(u128::from(u64::MAX)) as u64);
            scheduling
                .cpu_window_start_ns
                .set(now_ns.saturating_sub(t_tgt));
        }

        if running {
            scheduling.cpu_estimate.set(
                scheduling
                    .cpu_estimate
                    .get()
                    .saturating_add(elapsed_ns.saturating_mul(1u64 << SCHED_TICK_SHIFT)),
            );
        }

        scheduling.cpu_last_update_ns.set(now_ns);
    }

    /// Removes exited records from the registry before reclaiming them.
    fn reap_exited(&self, cpu_id: usize) {
        loop {
            let exited = {
                let mut cpu = self.cpu(cpu_id).lock();
                cpu.exited.pop()
            };
            let Some(thread) = exited else {
                return;
            };

            if let Some(root) = thread_ref(&thread).address_space_root()
                && crate::mem::address_space_root_active(root)
            {
                let space = thread_ref(&thread)
                    .take_address_space()
                    .expect("sched: exited user thread lost its address space");
                self.retired_address_spaces.lock().push((root, space));
                crate::mem::release_inactive_address_space_roots();
            }

            unregister_thread(thread);
            // SAFETY: exited threads were removed from all run/current queues
            // and the live-thread registry before reaching the reaper.
            unsafe { free_thread(thread.as_ptr()) };
        }
    }

    /// Releases retired address spaces and drains the per-CPU reaper lists.
    fn reap_all_exited(&self) {
        let mut retired = self.retired_address_spaces.lock();
        let mut index = 0;
        while index < retired.len() {
            if crate::mem::address_space_root_active(retired[index].0) {
                index += 1;
            } else {
                retired.swap_remove(index);
            }
        }
        drop(retired);

        for cpu_id in 0..self.cpu_count {
            self.reap_exited(cpu_id);
        }
        super::thread::reap_thread_lifetimes();
    }

    /// Makes an exited thread reclaimable after the context switch.
    fn publish_deferred_exit(&self) {
        let _preempt = smp::disable_preemption();
        let cpu_id = arch::thiscpu().id;
        let _reap = {
            let mut cpu = self.cpu(cpu_id).lock();
            cpu.deferred_exit
                .take()
                .map(|thread| cpu.exited.push(thread))
        };
    }

    /// Applies a new nice value and re-places the thread if it is queued.
    ///
    /// The nice value itself is published atomically, so the recomputed
    /// priority only needs the owning CPU's lock to move the thread between
    /// run-queue buckets.
    fn apply_nice(&self, thread: ThreadPtr, nice: i8) {
        thread_ref(&thread).set_nice(nice);
        self.reprioritize(thread, |scheduler, thread| {
            scheduler.priority_update(thread);
        });
    }

    /// Gives up the rest of the running thread's timeslice.
    ///
    /// The thread stays runnable and is requeued behind its peers of equal
    /// priority rather than at the preemption point, so a caller spinning on a
    /// lock cannot starve the thread it is waiting for. The switch itself is
    /// left to `trap_return`, which already runs on the way out of the syscall.
    fn yield_current(&self) {
        let _preempt = smp::disable_preemption();
        let cpu_id = arch::thiscpu().id;
        let mut cpu = self.cpu(cpu_id).lock();
        let Some(current_ptr) = cpu.current_thread() else {
            return;
        };
        let current = thread_ref(&current_ptr);
        if current.is_idle() {
            return;
        }
        current.scheduling.slice_ns.set(0);
        current.scheduling.slice_ended.set(true);
        cpu.need_resched = true;
    }

    /// Sets or clears the priority lent to `thread` by blocked lock waiters.
    fn adjust_boost(&self, thread: ThreadPtr, boost: Option<u8>) {
        self.reprioritize(thread, |_, thread| {
            let scheduling = &thread.scheduling;
            match boost {
                Some(priority) => {
                    scheduling
                        .boost_count
                        .set(scheduling.boost_count.get().saturating_add(1));
                    scheduling
                        .lent_priority
                        .set(scheduling.lent_priority.get().min(priority));
                }
                None => {
                    scheduling
                        .boost_count
                        .set(scheduling.boost_count.get().saturating_sub(1));
                    if scheduling.boost_count.get() == 0 {
                        scheduling.lent_priority.set(u8::MAX);
                    }
                }
            }
            scheduling.refresh_priority(thread);
        });
    }

    /// Recomputes a thread's priority under its owning CPU's lock, moving it
    /// between run-queue buckets when it is queued.
    fn reprioritize(&self, thread: ThreadPtr, update: impl FnOnce(&Self, &Thread)) {
        let mut cpu = loop {
            let owner_cpu = thread_ref(&thread).cpu();
            let cpu = self.cpu(owner_cpu).lock();
            if thread_ref(&thread).cpu() == owner_cpu {
                break cpu;
            }
            // A boost/release changes a reference count. Dropping it on a
            // migration race leaks or loses inheritance. Statclock cannot
            // reconstruct that count.
        };

        let record = thread_ref(&thread);
        if record.observed_state() == ThreadState::Exited {
            return;
        }

        let previous_priority = record.priority();
        update(self, record);
        if record.priority() == previous_priority {
            return;
        }

        if !record.is_runq_linked() {
            if cpu.current_thread() == Some(thread)
                && cpu.best_runnable().is_some_and(|next| {
                    should_preempt(thread_ref(&next).priority(), record.priority(), false)
                })
            {
                cpu.need_resched = true;
            }
            return;
        }

        cpu.dequeue_thread(thread);
        cpu.enqueue_existing(thread, EnqueueKind::Normal);
    }
}

/// Registers a newly created thread in the global live-thread list.
fn register_thread(thread: ThreadPtr) {
    let mut all = ALL_THREADS.lock();
    // SAFETY: the thread allocation stays live until the reaper unlinks it in
    // `unregister_thread` and then frees it.
    all.get_or_insert_with(|| LinkedList::new(AllThreadAdapter::NEW))
        .push_back(unsafe { UnsafeRef::from_raw(thread.as_ptr()) });
}

/// Removes a thread from the global live-thread list before it is freed.
fn unregister_thread(thread: ThreadPtr) {
    let mut all = ALL_THREADS.lock();
    let Some(list) = all.as_mut() else {
        return;
    };
    // SAFETY: the thread is either linked in this list or unlinked. Both are
    // valid inputs for a cursor created from its own link.
    unsafe {
        if thread.as_ref().all_link.is_linked() {
            list.cursor_mut_from_ptr(thread.as_ptr()).remove();
        }
    }
}

/// Runs `f` for every live thread that belongs to `pid`.
///
/// The registry lock is held across the callback on purpose: membership in
/// `ALL_THREADS` is what keeps a thread allocation alive, because the reaper
/// must acquire this same lock in `unregister_thread` before it can call
/// `free_thread`. Snapshotting pointers and releasing the lock first would let
/// a thread be freed before the callback dereferenced it.
///
/// Lock order is `ALL_THREADS` then the per-CPU scheduler lock. The reaper
/// releases its CPU lock before unregistering, so there is no cycle.
fn for_each_process_thread(pid: usize, mut f: impl FnMut(ThreadPtr)) {
    let all = ALL_THREADS.lock();
    let Some(list) = all.as_ref() else {
        return;
    };

    let mut cursor = list.front();
    while let Some(thread) = cursor.clone_pointer() {
        if thread.belongs_to_process(pid) {
            f(linked_thread_ptr(thread));
        }
        cursor.move_next();
    }
}

/// Runs `f` on the live thread whose identifier is `tid`.
///
/// Threads that have already exited are skipped even though the reaper may not
/// have unlinked them yet, so callers such as `tgkill` cannot address a thread
/// that is only still present because reclamation is asynchronous.
///
/// The registry lock is held across the callback for the same reason as in
/// [`for_each_process_thread`]: it is what keeps the allocation alive.
fn with_thread<R>(tid: usize, f: impl FnOnce(ThreadPtr) -> R) -> Option<R> {
    let all = ALL_THREADS.lock();
    let list = all.as_ref()?;
    let mut cursor = list.front();
    while let Some(thread) = cursor.clone_pointer() {
        if thread.id == tid && thread.observed_state() != ThreadState::Exited {
            return Some(f(linked_thread_ptr(thread)));
        }
        cursor.move_next();
    }
    None
}

/// Returns the explicit CPU mask of a live userspace thread, if set.
pub(super) fn thread_affinity(tid: usize) -> Option<Option<Arc<[u8]>>> {
    with_thread(tid, |pointer| {
        let thread = thread_ref(&pointer);
        (!thread.is_kernel()).then(|| thread.affinity())
    })?
}

/// Changes the mask while holding the stable owning CPU's scheduler lock.
pub(super) fn set_thread_affinity(tid: usize, mask: Arc<[u8]>) -> bool {
    let scheduler = scheduler();
    let Some((previous, kick)) = with_thread(tid, |pointer| {
        let thread = thread_ref(&pointer);
        if thread.is_kernel() {
            return None;
        }
        loop {
            let owner = thread.cpu();
            let mut cpu = scheduler.cpu(owner).lock();
            if thread.cpu() != owner {
                continue;
            }
            let state = thread.observed_state();
            if state == ThreadState::Exited {
                return None;
            }
            let excludes_owner = !mask_contains(&mask, owner);
            let previous = thread.swap_affinity(Some(Arc::clone(&mask)));
            let kick = excludes_owner && matches!(state, ThreadState::Ready | ThreadState::Running);
            if kick {
                cpu.affinity_pending |= thread.is_runq_linked();
                cpu.need_resched = true;
            }
            return Some((previous, kick.then_some(owner)));
        }
    })
    .flatten() else {
        return false;
    };
    drop(previous);
    if let Some(cpu) = kick {
        let _preempt = smp::disable_preemption();
        scheduler.kick_cpu(cpu, Some(arch::thiscpu().id), CpuKick::Resched);
    }
    true
}

/// Recovers the stored allocation pointer from a live intrusive list entry.
fn linked_thread_ptr(thread: UnsafeRef<Thread>) -> ThreadPtr {
    NonNull::new(UnsafeRef::into_raw(thread)).expect("sched: null thread link")
}

/// Borrows a record while its execution, registry entry, or reaper owns it.
#[inline]
fn thread_ref(thread: &ThreadPtr) -> &Thread {
    // SAFETY: callers retain the live allocation through the borrow.
    unsafe { thread.as_ref() }
}

fn window_length_ns(thread: &Thread) -> u64 {
    thread
        .scheduling
        .cpu_last_update_ns
        .get()
        .saturating_sub(thread.scheduling.cpu_window_start_ns.get())
        .max(1)
}
/// Applies the local and remote rules for immediate priority preemption.
fn should_preempt(priority: u8, current: u8, remote: bool) -> bool {
    if priority >= current {
        return false;
    }

    if current >= MIN_IDLE {
        return true;
    }

    if priority < MIN_KERN {
        return true;
    }

    remote && priority <= MAX_INTERACT && current > MAX_INTERACT
}

fn scheduler() -> &'static Scheduler {
    SCHEDULER.get().expect("sched: init before use")
}

/// Marks the receiving CPU's current thread for a scheduling decision.
pub(crate) fn request_reschedule_ipi() {
    let Some(cpu) = arch::thiscpu_opt() else {
        return;
    };
    let Some(per_cpu) = smp::core_local(cpu.id).and_then(|core| core.scheduler.get()) else {
        return;
    };

    per_cpu.state.lock().need_resched = true;
}

/// Re-arms a remote CPU's local timer without forcing a context switch.
pub(crate) fn request_deadline_refresh_ipi() {
    let Some(cpu) = arch::thiscpu_opt() else {
        return;
    };
    let Some(scheduler) = SCHEDULER.get() else {
        return;
    };

    clock::set_scheduler_deadline(scheduler.current_deadline(cpu.id, clock::monotonic_ns()));
}

// Keep long-term load distribution and thread reaping out of the trap-return
// hot path and in ordinary thread context.
/// Reaps retired scheduler resources and periodically balances CPU load.
fn maintenance_thread() {
    let mut random = clock::monotonic_ns() ^ 0x9E37_79B9_7F4A_7C15;
    let mut next_balance = clock::monotonic_ns().saturating_add(balance_delay_ns(&mut random));
    loop {
        // Reset before draining: a concurrent publication is either included
        // in this pass or leaves a persistent notification for the next one.
        REAP_READY.reset();
        scheduler().reap_all_exited();
        let now = clock::monotonic_ns();
        if now >= next_balance {
            if scheduler().cpu_count > 1 {
                let _ = scheduler().rebalance_once();
            }
            next_balance = now.saturating_add(balance_delay_ns(&mut random));
        }
        let _ = clock::wait_timeout(
            &REAP_READY,
            Duration::from_nanos(next_balance.saturating_sub(now)),
        );
    }
}

/// Varies the balance interval to avoid periodic alignment with other work.
fn balance_delay_ns(random: &mut u64) -> u64 {
    if *random == 0 {
        *random = 0xA076_1D64_78BD_642F;
    }
    *random ^= *random << 13;
    *random ^= *random >> 7;
    *random ^= *random << 17;

    (SCHED_BALANCE_INTERVAL_NS / 2).saturating_add(*random % SCHED_BALANCE_INTERVAL_NS)
}

/// Builds scheduler state and queues the first CPU0 kernel task.
pub fn bootstrap<F, R>(init_task: F)
where
    F: FnOnce() -> R + Send + 'static,
{
    if SCHEDULER.get().is_some() {
        return;
    }

    SCHEDULER.call_once(|| Scheduler::new(smp::cpu_count()));
    scheduler().bootstrap(init_task);
}

/// Starts scheduling on the current CPU and never returns.
pub fn start() -> ! {
    scheduler().start_current_cpu()
}

/// Spawns a regular timeshare kernel thread and returns its thread ID.
pub fn run<F, R>(task: F) -> usize
where
    F: FnOnce() -> R + Send + 'static,
{
    scheduler().spawn(task)
}

/// Spawns the initial thread of a userspace process.
pub(crate) fn run_user(process: Arc<Process>, entry: u64, stack: u64) -> usize {
    let tid = process.pid();
    scheduler().spawn_user(process, UserStart::Process { entry, stack }, tid, 0)
}

/// Spawns another userspace thread in an existing process.
pub(crate) fn run_user_thread(
    process: Arc<Process>,
    tid: usize,
    entry: u64,
    stack: u64,
    thread_pointer: u64,
) -> usize {
    scheduler().spawn_user(
        process,
        UserStart::Thread { entry, stack },
        tid,
        thread_pointer,
    )
}

/// Spawns a fork child from the current user syscall frame.
pub(crate) fn run_forked_user(
    process: Arc<Process>,
    parent_frame: &TrapFrame,
    thread_pointer: u64,
) -> usize {
    let tid = process.pid();
    scheduler().spawn_user(process, UserStart::Fork(parent_frame), tid, thread_pointer)
}

/// Spawns an interrupt-thread style task with the supplied argument.
pub fn create_ithread<F, R>(task: F, arg: u64) -> usize
where
    F: FnOnce(u64) -> R + Send + 'static,
{
    scheduler().spawn_ithread(task, arg, MAX_ITHD)
}

/// Spawns an interrupt-thread style task at a ULE ithread priority in `0..=7`.
pub fn create_ithread_with_priority<F, R>(task: F, arg: u64, priority: u8) -> usize
where
    F: FnOnce(u64) -> R + Send + 'static,
{
    scheduler().spawn_ithread(task, arg, priority)
}

/// Lowest nice value, granting the most CPU share.
pub(crate) use crate::sys::thread::NICE_MIN;

/// Highest nice value, granting the least CPU share.
pub(crate) use crate::sys::thread::NICE_MAX;

/// Before scheduler publication, only the bootstrap CPU executes kernel code.
pub(crate) fn in_bootstrap() -> bool {
    SCHEDULER.get().is_none()
}

/// Returns the thread currently executing on this CPU.
pub(crate) fn current_thread() -> *mut Thread {
    current_thread_opt().expect("sched: current thread unavailable")
}

/// Returns the current thread on this CPU, if scheduling has started.
pub(crate) fn current_thread_opt() -> Option<*mut Thread> {
    arch::thiscpu_opt()?;
    // SAFETY: the local base was initialized before the check above and stays
    // valid on every CPU to which this continuation can migrate.
    let thread = unsafe { arch::current_thread_pointer() } as *mut Thread;
    NonNull::new(thread).map(NonNull::as_ptr)
}

/// Applies `nice` to every live thread of `pid`.
///
/// Returns the number of threads updated.
pub(crate) fn set_process_nice(pid: usize, nice: i8) -> usize {
    let nice = nice.clamp(NICE_MIN, NICE_MAX);
    let scheduler = scheduler();
    let mut updated = 0usize;
    for_each_process_thread(pid, |thread| {
        scheduler.apply_nice(thread, nice);
        updated += 1;
    });
    updated
}

/// Returns the nice value of any live thread belonging to `pid`.
pub(crate) fn process_nice(pid: usize) -> Option<i8> {
    let mut nice = None;
    for_each_process_thread(pid, |thread| {
        if nice.is_none() {
            nice = Some(thread_ref(&thread).nice());
        }
    });
    nice
}

/// Lends `priority` to `thread` while a waiter blocks on a lock it holds.
///
/// Every call must be paired with exactly one [`unboost_priority`].
pub(crate) fn boost_priority(thread: &super::thread::ThreadLifetime, priority: u8) {
    if let Some(scheduler) = SCHEDULER.get() {
        thread.with_live(|thread| {
            let thread = NonNull::new(thread).expect("live thread token");
            scheduler.adjust_boost(thread, Some(priority));
        });
    }
}

/// Releases one priority boost, or ignores an owner already reaped.
pub(crate) fn unboost_priority(thread: &super::thread::ThreadLifetime) {
    if let Some(scheduler) = SCHEDULER.get() {
        thread.with_live(|thread| {
            let thread = NonNull::new(thread).expect("live thread token");
            scheduler.adjust_boost(thread, None);
        });
    }
}

/// Publishes a thread whose final stack switch has completed.
pub(crate) fn publish_deferred_exit() {
    scheduler().publish_deferred_exit();
}

/// Parks the current thread until a matching wake event occurs.
pub(crate) fn park_current(thread: *mut Thread, seq: u64) {
    scheduler().park_current(thread, seq)
}

/// Wakes a previously parked thread and requeues it on a target CPU.
pub(crate) fn wake(thread: *mut Thread, seq: u64) -> bool {
    scheduler().wake_thread(thread, seq)
}

/// Terminates the current thread and immediately schedules a replacement.
pub fn exit_current() -> ! {
    scheduler().exit_current()
}

/// Yields the rest of the current thread's timeslice to other runnable work.
pub(crate) fn yield_current() {
    if arch::thiscpu_opt().is_none() {
        return;
    }
    let Some(scheduler) = SCHEDULER.get() else {
        return;
    };
    scheduler.yield_current();
}

/// Returns whether `tid` is a live thread of `pid`.
pub(crate) fn thread_belongs_to(tid: usize, pid: usize) -> bool {
    with_thread(tid, |thread| thread_ref(&thread).belongs_to_process(pid)).unwrap_or(false)
}

/// Returns the process that owns a live userspace thread.
pub(crate) fn thread_process(tid: usize) -> Option<Arc<crate::proc::Process>> {
    with_thread(tid, |thread| thread_ref(&thread).process()).flatten()
}

/// Sets the debug name of a live thread belonging to `pid`.
///
/// Returns whether the thread was found.
pub(crate) fn set_thread_name(tid: usize, pid: usize, name: &[u8]) -> bool {
    with_thread(tid, |thread| {
        let thread = thread_ref(&thread);
        if !thread.belongs_to_process(pid) {
            return false;
        }
        thread.set_name(name);
        true
    })
    .unwrap_or(false)
}

/// Reads the debug name of a live thread belonging to `pid`.
pub(crate) fn thread_name(tid: usize, pid: usize) -> Option<([u8; ThreadName::CAPACITY], usize)> {
    with_thread(tid, |thread| {
        let thread = thread_ref(&thread);
        if !thread.belongs_to_process(pid) {
            return None;
        }
        let mut buffer = [0u8; ThreadName::CAPACITY];
        let length = thread.read_name(&mut buffer);
        Some((buffer, length))
    })
    .flatten()
}

/// Handles reschedule decisions before returning from a trap.
pub fn trap_return(frame: &mut TrapFrame) -> *mut TrapFrame {
    scheduler().trap_return(arch::thiscpu().id, frame)
}
