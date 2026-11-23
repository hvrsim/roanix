//! Deferred work and timers.
//!
//! Interrupt handlers must stay short, and bus transactions frequently need to
//! sleep, so drivers need somewhere to run work that cannot happen in interrupt
//! context. A work queue is a kernel thread with a bounded pending list. A
//! timer is a callback scheduled against the monotonic clock.
//!
//! Module teardown first closes admission and joins the workers. Driver removal
//! can then use the remaining handles to destroy its work objects before the
//! framework sweeps any registrations it still owns.

use alloc::{sync::Arc, vec::Vec};
use core::time::Duration;
use core::{
    ffi::c_void,
    sync::atomic::{AtomicPtr, Ordering},
};

use crate::sys::{
    clock,
    event::Event,
    executor::{SerialExecutor, SubmitError},
    sched,
    smp::IrqSpinLock,
    sync::{Mutex, Once},
    thread::Thread,
};

use super::{
    error::{Error, Result},
    module::{self, Module},
    obj::{ObjHeader, framework_object},
};

/// Largest number of items one queue may hold.
pub const MAX_PENDING: usize = 4096;

/// Callback executed by a work queue or timer.
pub type WorkFn = unsafe extern "C" fn(context: *mut c_void, argument: u64);

/// One pending callback queued for deferred execution.
struct Item {
    /// ABI callback invoked by the queue executor.
    callback: WorkFn,
    /// Opaque driver pointer retained until the callback has finished.
    context: *mut c_void,
    /// Scalar payload passed alongside the callback context.
    argument: u64,
}

// SAFETY: the queue's module remains live until all accepted work drains.
unsafe impl Send for Item {}

impl Item {
    /// Consumes this work item by invoking the retained callback.
    fn run(self) {
        // SAFETY: queue_work requires callback resources to outlive queue drain.
        unsafe { (self.callback)(self.context, self.argument) };
    }
}

/// A thread-backed queue of deferred callbacks.
#[repr(C)]
pub struct WorkQueue {
    /// ABI identity and lifecycle of the work queue.
    header: ObjHeader,
    /// Module that owns the queue and its submitted callbacks.
    owner: Option<Arc<Module>>,
    /// Bounded serial executor that accepts, orders, and drains callbacks.
    executor: SerialExecutor<()>,
}

framework_object!(WorkQueue);

/// A callback scheduled against the monotonic clock.
#[repr(C)]
pub struct Timer {
    /// ABI identity and lifecycle of this timer.
    header: ObjHeader,
    /// Protects rearming, expiry claims, and shutdown against concurrent callers.
    control: IrqSpinLock<TimerState>,
    /// Current worker thread, used to reject self-destruction.
    worker: AtomicPtr<Thread>,
    /// Module that owns the timer callback and its context.
    owner: Option<Arc<Module>>,
    /// Callback invoked by the timer worker after an expiry is claimed.
    callback: WorkFn,
    /// Opaque driver pointer passed to every timer callback.
    context: *mut c_void,
    /// Scalar payload passed to every timer callback.
    argument: u64,
    /// Wakes the worker when explicit changes may alter what it waits for.
    wake: Event,
    /// Signals that the timer worker can no longer invoke callback code.
    finished: Event,
}

/// A deadline and optional repeat interval, both in monotonic nanoseconds.
#[derive(Clone, Copy)]
struct Alarm {
    /// Absolute expiry time on the monotonic clock in nanoseconds.
    deadline: u64,
    /// Repeat interval in nanoseconds. Zero selects a one-shot alarm.
    period: u64,
}

/// Serializes claiming an expiry with explicit arm, cancel, and destroy.
#[derive(Default)]
struct TimerState {
    /// Next scheduled expiry, or `None` while disarmed or executing.
    alarm: Option<Alarm>,
    /// Changes on explicit arm or cancel so an earlier callback cannot overwrite the new
    /// schedule.
    revision: u64,
    /// Closes timer admission and directs the worker to exit.
    stopping: bool,
}

framework_object!(Timer);

// SAFETY: the callback and context belong to the timer's owning module, which
// cannot unload until the timer is cancelled and its thread has exited.
unsafe impl Send for Timer {}
// SAFETY: timer state is protected by the control lock and the callback runs
// on a single dedicated thread.
unsafe impl Sync for Timer {}

/// Module-owned background work objects available for teardown.
struct Registry {
    /// Published work queues that remain discoverable during module removal.
    queues: Mutex<Vec<Arc<WorkQueue>>>,
    /// Published timers that remain discoverable during module removal.
    timers: Mutex<Vec<Arc<Timer>>>,
}

/// Work and timer registry created during device startup.
static REGISTRY: Once<Registry> = Once::new();

/// Initializes the lists of published queues and timers.
pub(crate) fn init() {
    REGISTRY.call_once(|| Registry {
        queues: Mutex::new(Vec::new()),
        timers: Mutex::new(Vec::new()),
    });
}

/// Returns the initialized registry for deferred work.
fn registry() -> Result<&'static Registry> {
    REGISTRY.get().ok_or(Error::NotInitialized)
}

/// Creates a work queue served by its own kernel thread.
pub fn create_queue(owner: Option<&Arc<Module>>, name: &str) -> Result<Arc<WorkQueue>> {
    let _owner = module::pin_owner(owner, false)?;
    if name.is_empty() || name.len() > 64 {
        return Err(Error::InvalidArgument);
    }

    let registry = registry()?;
    let header = ObjHeader::new();
    let queue = Arc::new(WorkQueue {
        header,
        owner: owner.cloned(),
        executor: SerialExecutor::new((), MAX_PENDING),
    });
    registry.queues.lock().push(queue.clone());

    Ok(queue)
}

/// Appends a callback to a work queue.
///
/// # Safety
///
/// `callback` must follow the work ABI. Its code and `context` must stay valid
/// until the accepted item finishes or the queue drains.
pub unsafe fn queue_work(
    queue: &Arc<WorkQueue>,
    callback: WorkFn,
    context: *mut c_void,
    argument: u64,
) -> Result<()> {
    let _owner = module::pin_owner(queue.owner.as_ref(), false)?;
    let item = Item {
        callback,
        context,
        argument,
    };

    queue
        .executor
        .submit(move |_| item.run())
        .map_err(submit_error)
}

/// Maps full and closed executor conditions to driver-framework errors.
fn submit_error(error: SubmitError) -> Error {
    match error {
        SubmitError::Closed => Error::NoDevice,
        SubmitError::Full => Error::NoSpace,
    }
}

/// Waits for work accepted before a queue barrier. Later work may still run.
/// Calling from this queue's own callback is rejected.
pub fn flush_queue(queue: &Arc<WorkQueue>) {
    loop {
        match queue.executor.flush() {
            Ok(()) => return,
            Err(SubmitError::Full) => clock::sleep(Duration::from_micros(50)),
            Err(SubmitError::Closed) => {
                queue.executor.shutdown();
                return;
            }
        }
    }
}

/// Closes admission and joins all accepted work before releasing module code.
/// Every concurrent destroy caller waits for completion.
pub fn destroy_queue(queue: &Arc<WorkQueue>) -> Result<()> {
    queue.header.set_state(super::obj::ObjState::Removing);
    queue.executor.shutdown();
    if let Ok(registry) = registry() {
        registry
            .queues
            .lock()
            .retain(|entry| !Arc::ptr_eq(entry, queue));
    }
    queue.header.poison();
    Ok(())
}

/// Creates a timer bound to its own kernel thread.
///
/// # Safety
///
/// `callback` must follow the work ABI. Its code and `context` must stay valid
/// until timer destruction has joined the worker.
pub unsafe fn create_timer(
    owner: Option<&Arc<Module>>,
    callback: WorkFn,
    context: *mut c_void,
    argument: u64,
) -> Result<Arc<Timer>> {
    let _owner = module::pin_owner(owner, false)?;
    let registry = registry()?;
    let header = ObjHeader::new();
    let timer = Arc::new(Timer {
        control: IrqSpinLock::new(TimerState::default()),
        worker: AtomicPtr::new(core::ptr::null_mut()),
        header,
        owner: owner.cloned(),
        callback,
        context,
        argument,
        wake: Event::new(),
        finished: Event::new(),
    });
    registry.timers.lock().push(timer.clone());

    let worker = timer.clone();
    sched::run(move || worker.run());
    Ok(timer)
}

impl Timer {
    /// Waits for the next alarm or an explicit schedule change.
    fn run(&self) {
        self.worker
            .store(sched::current_thread(), Ordering::Release);
        loop {
            // Reset before reading the schedule. A concurrent change is either
            // visible under the lock or leaves a signal for the wait below.
            self.wake.reset();
            let mut control = self.control.lock();
            if control.stopping {
                break;
            }

            let Some(alarm) = control.alarm else {
                drop(control);
                self.wake.wait();
                continue;
            };
            let now = clock::monotonic_ns();
            if now < alarm.deadline {
                drop(control);
                clock::wait_timeout(&self.wake, Duration::from_nanos(alarm.deadline - now));
                continue;
            }

            control.alarm = None;
            let revision = control.revision;
            drop(control);

            // SAFETY: destruction joins this thread before the callback
            // context or its module can be released.
            unsafe { (self.callback)(self.context, self.argument) };

            let mut control = self.control.lock();
            if alarm.period != 0 && !control.stopping && control.revision == revision {
                control.alarm = Some(Alarm {
                    deadline: clock::monotonic_ns().saturating_add(alarm.period),
                    period: alarm.period,
                });
            }
        }

        self.worker.store(core::ptr::null_mut(), Ordering::Release);
        self.finished.signal();
    }
}

/// Arms a timer to fire after `delay_ns`, repeating when `period_ns` is nonzero.
/// An explicit arm or cancel takes precedence over the current callback's repeat.
pub fn arm_timer(timer: &Timer, delay_ns: u64, period_ns: u64) -> Result<()> {
    let _owner = module::pin_owner(timer.owner.as_ref(), false)?;
    let mut control = timer.control.lock();
    if control.stopping {
        return Err(Error::NoDevice);
    }

    control.revision = control.revision.wrapping_add(1);
    control.alarm = Some(Alarm {
        deadline: clock::monotonic_ns().saturating_add(delay_ns),
        period: period_ns,
    });

    drop(control);
    timer.wake.signal();
    Ok(())
}

/// Disarms future expiries. A callback that already started may finish.
pub fn cancel_timer(timer: &Timer) {
    let mut control = timer.control.lock();
    control.revision = control.revision.wrapping_add(1);
    control.alarm = None;

    drop(control);
    timer.wake.signal();
}

/// Destroys a timer after its thread exits.
pub fn destroy_timer(timer: &Arc<Timer>) -> Result<()> {
    stop_timer(timer);
    if let Ok(registry) = registry() {
        registry
            .timers
            .lock()
            .retain(|entry| !Arc::ptr_eq(entry, timer));
    }
    timer.header.poison();
    Ok(())
}

/// Closes timer admission and joins any callback already running.
fn stop_timer(timer: &Timer) {
    crate::sys::context::assert_sleepable("timer: destroy");
    assert_ne!(
        timer.worker.load(Ordering::Acquire),
        sched::current_thread(),
        "timer: callback cannot destroy itself"
    );
    let mut control = timer.control.lock();
    control.stopping = true;
    control.alarm = None;
    drop(control);
    timer.wake.signal();
    timer.finished.wait();
}

/// Quiesces the callbacks before driver teardown while keeping their handles
/// usable by remove callbacks that explicitly destroy their work resources.
pub(super) fn quiesce_module_workers(module: &Arc<Module>) {
    for timer in owned_timers(module) {
        stop_timer(&timer);
    }
    for queue in owned_queues(module) {
        queue.executor.shutdown();
    }
}

/// Drops the registrations left after driver removal.
pub(super) fn remove_module_workers(module: &Arc<Module>) {
    for timer in owned_timers(module) {
        let _ = destroy_timer(&timer);
    }
    for queue in owned_queues(module) {
        let _ = destroy_queue(&queue);
    }
}

/// Collects a module's timers without holding the registry lock during shutdown.
fn owned_timers(module: &Arc<Module>) -> Vec<Arc<Timer>> {
    let Ok(registry) = registry() else {
        return Vec::new();
    };
    registry
        .timers
        .lock()
        .iter()
        .filter(|timer| {
            timer
                .owner
                .as_ref()
                .is_some_and(|owner| Arc::ptr_eq(owner, module))
        })
        .cloned()
        .collect()
}

/// Collects a module's queues without holding the registry lock during shutdown.
fn owned_queues(module: &Arc<Module>) -> Vec<Arc<WorkQueue>> {
    let Ok(registry) = registry() else {
        return Vec::new();
    };
    registry
        .queues
        .lock()
        .iter()
        .filter(|queue| {
            queue
                .owner
                .as_ref()
                .is_some_and(|owner| Arc::ptr_eq(owner, module))
        })
        .cloned()
        .collect()
}
