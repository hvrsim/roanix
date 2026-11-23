//! The probe engine.
//!
//! Binding is deliberately not protected by one global lock: probe callbacks
//! allocate, map registers, sleep, and frequently register child devices, so
//! holding a lock across them would deadlock. Exclusivity is instead obtained
//! per device with an atomic state transition, and only the deferred list is
//! guarded.
//!
//! When a driver cannot proceed because a service it needs has not been
//! published yet, it returns [`Error::Deferred`] and the device is parked. Any
//! topology change - a new module, driver, bus, device, or interface - rescans
//! the parked devices. This is what makes inter-driver dependencies work
//! regardless of the order modules happen to load in.

use alloc::{
    sync::{Arc, Weak},
    vec::Vec,
};
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

use log::{debug, warn};

use crate::sys::sync::{Mutex, Once};

use super::{
    driver::{self, Driver},
    error::{Error, Result},
    module,
    tree::{self, Device, state},
};

/// Coordinates synchronous probe calls and deferred retries across CPUs.
struct Engine {
    /// Devices awaiting a prerequisite, held weakly so retirement can reclaim them.
    deferred: Mutex<Vec<Weak<Device>>>,
    /// Number of callers participating in probe or retry work.
    active: AtomicUsize,
    /// Records a topology change that calls for another scan.
    pending: AtomicBool,
}

/// Global probe coordinator initialized before enumeration begins.
static ENGINE: Once<Engine> = Once::new();

/// Creates the coordinator and its empty deferred queue at boot.
pub(crate) fn init() {
    ENGINE.call_once(|| Engine {
        deferred: Mutex::new(Vec::new()),
        active: AtomicUsize::new(0),
        pending: AtomicBool::new(false),
    });
}

/// Returns the coordinator once initial framework setup has completed.
fn engine() -> Option<&'static Engine> {
    ENGINE.get()
}

/// Offers `device` to every registered driver.
pub(super) fn attach(device: &Arc<Device>) {
    let Some(engine) = engine() else {
        return;
    };
    engine.active.fetch_add(1, Ordering::AcqRel);
    try_bind(device);
    finish_activity(engine);
}

/// Offers every unbound device to a newly registered driver.
pub(super) fn offer_driver(driver: &Arc<Driver>) {
    let Some(engine) = engine() else {
        return;
    };
    engine.active.fetch_add(1, Ordering::AcqRel);
    for device in tree::all() {
        if matches!(device.state(), state::UNBOUND | state::DEFERRED) {
            try_bind_with(&device, Some(driver));
        }
    }
    finish_activity(engine);
}

/// Unbinds every device currently claimed by `driver`.
pub(super) fn detach_driver(driver: &Arc<Driver>) -> Result<()> {
    for device in tree::all() {
        let bound = device
            .driver()
            .is_some_and(|current| Arc::ptr_eq(&current, driver));
        if bound {
            unbind(&device)?;
        }
    }
    Ok(())
}

/// Unbinds `device` from its driver, if any.
pub(super) fn detach(claim: &tree::Removal) -> Result<()> {
    unbind_claimed(claim.device())?;
    forget_deferred(claim.device());
    Ok(())
}

/// Requests a rescan of parked devices after a topology change.
pub fn retrigger() {
    let Some(engine) = engine() else {
        return;
    };
    // Join the activity count BEFORE publishing the request. Checking the
    // count first and storing afterwards used to lose requests that landed
    // between the last worker's drain and its exit. With this ordering, any
    // concurrent worker observing a nonzero count is guaranteed to observe
    // our flag (or be followed by our own slot draining it on exit).
    engine.active.fetch_add(1, Ordering::AcqRel);
    engine.pending.store(true, Ordering::Release);
    finish_activity(engine);
}

/// Leaves the activity count and lets the final caller drain a pending scan.
fn finish_activity(engine: &'static Engine) {
    let previous = engine.active.fetch_sub(1, Ordering::AcqRel);
    debug_assert!(previous != 0, "driver/probe: activity underflow");
    if previous == 1 && engine.pending.swap(false, Ordering::AcqRel) {
        rescan(engine);
    }
}

/// Retries deferred and unbound devices in bounded passes without holding the queue lock across probes.
fn rescan(engine: &'static Engine) {
    // A rescan can bind a device, which publishes interfaces and requests
    // another rescan. Bounding the passes keeps a pathological dependency
    // chain from looping forever while still resolving deep chains.
    /// Maximum retry passes before control returns to activity accounting.
    const MAX_PASSES: usize = 32;

    engine.active.fetch_add(1, Ordering::AcqRel);
    for _ in 0..MAX_PASSES {
        let parked: Vec<Arc<Device>> = {
            let mut deferred = engine.deferred.lock();
            let devices: Vec<Arc<Device>> = deferred.iter().filter_map(Weak::upgrade).collect();
            deferred.clear();
            devices
        };
        let unbound: Vec<Arc<Device>> = tree::all()
            .into_iter()
            .filter(|device| device.state() == state::UNBOUND)
            .collect();
        if parked.is_empty() && unbound.is_empty() {
            break;
        }

        engine.pending.store(false, Ordering::Release);
        for device in parked.iter().chain(unbound.iter()) {
            if matches!(device.state(), state::UNBOUND | state::DEFERRED) {
                try_bind(device);
            }
        }
        if !engine.pending.swap(false, Ordering::AcqRel) {
            break;
        }
    }
    // Drain through finish_activity rather than a bare decrement: a request
    // stored after the final in-loop swap used to be dropped here, parking
    // devices until some unrelated topology change happened to retrigger.
    finish_activity(engine);
}

/// Queues a device once and discards stale weak references while holding the queue lock.
fn park(device: &Arc<Device>) {
    let Some(engine) = engine() else {
        return;
    };
    let mut deferred = engine.deferred.lock();
    if deferred
        .iter()
        .filter_map(Weak::upgrade)
        .any(|parked| Arc::ptr_eq(&parked, device))
    {
        return;
    }
    deferred.retain(|entry| entry.strong_count() != 0);
    deferred.push(Arc::downgrade(device));
}

/// Removes the retired device and expired entries from the deferred queue.
fn forget_deferred(device: &Arc<Device>) {
    let Some(engine) = engine() else {
        return;
    };
    engine.deferred.lock().retain(|entry| {
        entry
            .upgrade()
            .is_some_and(|parked| !Arc::ptr_eq(&parked, device))
    });
}

/// Offers the device to the registered drivers using the normal match order.
fn try_bind(device: &Arc<Device>) {
    try_bind_with(device, None);
}

/// Attempts to bind `device`, optionally restricted to one candidate driver.
fn try_bind_with(device: &Arc<Device>, only: Option<&Arc<Driver>>) {
    let previous = device.state();
    if !matches!(previous, state::UNBOUND | state::DEFERRED) {
        return;
    }
    if !device.transition(previous, state::PROBING) {
        return;
    }

    let mut candidates: Vec<(i32, usize, Arc<Driver>)> = Vec::new();
    let drivers = match only {
        Some(driver) => alloc::vec![driver.clone()],
        None => driver::all(),
    };
    for candidate in drivers {
        match candidate.evaluate(device) {
            Ok(Some(result)) => candidates.push((result.score, result.data, candidate)),
            Ok(None) => {}
            Err(error) => debug!("bus match for {} failed: {error:?}", device.path()),
        }
    }
    if candidates.is_empty() {
        if previous == state::DEFERRED {
            device.set_state(state::DEFERRED);
            park(device);
        } else {
            device.set_state(state::UNBOUND);
        }
        return;
    }
    candidates.sort_unstable_by_key(|candidate| core::cmp::Reverse(candidate.0));

    for (_, match_data, candidate) in candidates {
        match bind_one(device, &candidate, match_data) {
            Ok(()) => {
                return;
            }
            Err(Error::Deferred) => {
                // The strongest candidate is waiting on a prerequisite. Binding
                // a weaker driver instead would claim the device with the wrong
                // implementation, so park it until the topology changes.
                device.set_state(state::DEFERRED);
                park(device);
                return;
            }
            // A driver declining hardware that is simply absent is the
            // normal outcome of probing a static device list, so it stays out
            // of the way at debug. Anything else means a driver that matched
            // the device could not drive it, which someone has to see.
            Err(Error::NoDevice) => {
                debug!("{} found no device at {}", candidate.name(), device.path())
            }
            Err(error) => {
                warn!(
                    "{} failed to probe {}: {error:?}",
                    candidate.name(),
                    device.path()
                );
            }
        }
    }
    device.set_state(state::UNBOUND);
}

/// Pins the driver and its providers, prepares the bus, then commits or rolls back the binding.
fn bind_one(device: &Arc<Device>, driver: &Arc<Driver>, match_data: usize) -> Result<()> {
    let _pin = driver.pin(false)?;
    let _activity = driver.begin_probe()?;
    // Pin the bus before recording the dependency, so no failure path between
    // the two can leave an edge behind that nothing will ever remove.
    let bus_pin = match device.bus() {
        Some(bus) => Some(super::bus::pin(bus)?),
        None => None,
    };

    let provider = device.owner().cloned();
    module::link(driver.owner(), provider.as_ref())?;

    // The bound driver keeps calling bus callbacks (cleanup, DMA ops), so its
    // module must pin the bus owner's image for as long as the binding lasts.
    let bus_owner = device.bus().and_then(|bus| bus.owner().cloned());
    if module::link(driver.owner(), bus_owner.as_ref()).is_err() {
        module::unlink(driver.owner(), provider.as_ref());
        return Err(Error::Deadlock);
    }

    let bus_prepared = match device.bus() {
        Some(bus) => match bus.prepare(device) {
            Ok(()) => true,
            Err(error) => {
                super::irq::release_device_mappings(device);
                module::unlink(driver.owner(), bus_owner.as_ref());
                module::unlink(driver.owner(), provider.as_ref());
                return Err(error);
            }
        },
        None => false,
    };
    drop(bus_pin);

    device.set_driver(Some(driver.clone()));
    match driver.probe(device, match_data) {
        Ok(()) => {
            driver.note_bound();
            device.set_state(state::BOUND);
            // A child probed synchronously during its parent's probe may be
            // waiting for an interface that just became visible.
            if device
                .interfaces()
                .iter()
                .any(|interface| interface.belongs_to(driver))
            {
                retrigger();
            }
            Ok(())
        }
        Err(error) => {
            device.set_driver(None);
            device.set_drvdata(0);
            release_driver_state(device, driver);
            if bus_prepared
                && let Some(bus) = device.bus()
                && let Ok(_pin) = super::bus::pin(bus)
            {
                bus.cleanup(device);
            }
            module::unlink(driver.owner(), bus_owner.as_ref());
            module::unlink(driver.owner(), provider.as_ref());
            Err(error)
        }
    }
}

/// Claims a device for teardown and leaves it published and unbound on success.
fn unbind(device: &Arc<Device>) -> Result<()> {
    let Some(claim) = tree::Removal::claim(device)? else {
        return Ok(());
    };
    unbind_claimed(claim.device())?;
    claim.finish(state::UNBOUND);
    Ok(())
}

/// Runs checked driver removal and releases the binding's resources and dependency edges.
fn unbind_claimed(device: &Arc<Device>) -> Result<()> {
    let Some(driver) = device.driver() else {
        return Ok(());
    };
    device.driver_interfaces_idle(&driver)?;
    let _pin = driver.pin(true)?;
    driver.remove(device)?;
    device.set_driver(None);
    device.set_drvdata(0);
    release_driver_state(device, &driver);

    if let Some(bus) = device.bus()
        && let Ok(_bus_pin) = module::pin_owner(bus.owner(), true)
    {
        bus.cleanup(device);
    }
    module::unlink(driver.owner(), device.owner());
    module::unlink(driver.owner(), device.bus().and_then(|bus| bus.owner()));
    driver.note_unbound();
    Ok(())
}

/// Releases framework state a driver may have left attached to `device`.
///
/// Drivers are expected to clean up in their remove callback, but a failed
/// probe or a misbehaving driver must not leak interrupts or interfaces.
fn release_driver_state(device: &Arc<Device>, driver: &Arc<Driver>) {
    for interface in device.interfaces() {
        if interface.belongs_to(driver) {
            // Admission closes in PROBING and REMOVING. Any existing users
            // are checked before unbind invokes the driver's remove callback.
            if let Err(error) = super::iface::withdraw(&interface) {
                debug_assert_eq!(error, Error::NotFound);
            }
        }
    }
    if let Some(owner) = driver.owner() {
        super::irq::release_device_module_interrupts(device, owner);
    } else {
        super::irq::release_device_mappings(device);
    }
}

/// Reports devices that never found a driver, for boot diagnostics.
pub fn report_unbound() {
    let mut deferred = Vec::new();
    tree::for_each(|device| {
        if device.state() == state::DEFERRED {
            deferred.push(device.path().into());
        }
    });
    for path in deferred {
        let path: alloc::string::String = path;
        debug!("{path} is still waiting for a prerequisite");
    }
}
