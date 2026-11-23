//! Driver registration and the driver side of binding.
//!
//! Registration validates the match table, attaches the driver to its bus,
//! and offers the new registration to the probe engine. That engine owns the
//! device-side transition and can invoke drivers on separate devices at once.
//!
//! Unregister takes the probe-admission lock before the registry lock and
//! withdraws the driver from matching. It releases both locks before calling
//! driver removal. If removal cannot finish, the registration becomes
//! available again with its remaining bindings intact.

use alloc::{boxed::Box, string::String, sync::Arc, vec::Vec};
use core::{
    ffi::c_void,
    sync::atomic::{AtomicU64, Ordering},
};

use crate::sys::sync::{Mutex, Once};

use super::{
    bus::{Attachment, Bus},
    error::{self, Error, Result},
    match_table::{self, MatchEntry, MatchResult},
    module::{self, Module},
    obj::{ObjHeader, ObjState, framework_object},
    tree::Device,
};

/// Maximum driver-name length in bytes.
pub const MAX_NAME: usize = 64;

/// Claims a device. Returning [`Error::Deferred`] parks the device for retry.
pub type ProbeFn =
    unsafe extern "C" fn(context: *mut c_void, device: *const c_void, match_data: usize) -> i32;
/// Releases a device previously claimed by [`ProbeFn`].
pub type RemoveFn = unsafe extern "C" fn(context: *mut c_void, device: *const c_void);

/// Callbacks a driver implements.
pub struct DriverOps {
    /// Required probe callback.
    pub probe: ProbeFn,
    /// Legacy mandatory remove callback, which must complete disconnection.
    pub remove: Option<RemoveFn>,
    /// Checked removal. Errors preserve the binding and framework resources.
    pub try_remove: Option<unsafe extern "C" fn(*mut c_void, *const c_void) -> i32>,
    /// Context passed to every callback.
    pub context: *mut c_void,
}

/// A registered driver.
#[repr(C)]
pub struct Driver {
    /// ABI identity and registration lifecycle of this driver.
    header: ObjHeader,
    /// Unique name used to identify the registration and its diagnostics.
    name: Box<str>,
    /// Module that provides the driver code and callback context.
    owner: Option<Arc<Module>>,
    /// Required bus, or `None` for devices without a bus.
    bus: Option<Arc<Bus>>,
    /// Retains the bus registration until every device detaches.
    bus_attachment: Mutex<Option<Attachment>>,
    /// Offset added to each successful match score.
    priority: i32,
    /// Validated hardware match table used when the bus provides no override.
    matches: Box<[MatchEntry]>,
    /// Immutable probe and removal callbacks and their context.
    ops: DriverOps,
    /// Number of devices currently bound to this registration.
    bound: AtomicU64,
    /// Counts admitted binding transactions through publication of the binding.
    /// Unregister holds this lock while withdrawing the driver from matching.
    probes: Mutex<usize>,
}

framework_object!(Driver);

// SAFETY: driver callbacks and context stay valid until the owning module is
// unloaded, and unload first unbinds every device this driver claimed.
unsafe impl Send for Driver {}
// SAFETY: the framework serialises binding transitions per device, and the ABI
// requires probe and remove to tolerate concurrent invocation on distinct
// devices.
unsafe impl Sync for Driver {}

impl Driver {
    /// Reserves a complete binding attempt while this driver is still live.
    pub(super) fn begin_probe(&self) -> Result<ProbeActivity<'_>> {
        let mut probes = self.probes.lock();
        if self.header.state() != ObjState::Live {
            return Err(Error::NoDevice);
        }

        *probes = probes.checked_add(1).ok_or(Error::Busy)?;
        Ok(ProbeActivity(self))
    }

    /// Returns the driver name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Returns the module that registered this driver.
    pub fn owner(&self) -> Option<&Arc<Module>> {
        self.owner.as_ref()
    }

    /// Returns the number of devices currently bound to this driver.
    pub fn bound_count(&self) -> u64 {
        self.bound.load(Ordering::Acquire)
    }

    /// Scores this driver against `device`.
    pub(super) fn evaluate(self: &Arc<Self>, device: &Arc<Device>) -> Result<Option<MatchResult>> {
        // A snapshot taken before an unregister claim must not match.
        if self.header.state() != ObjState::Live {
            return Ok(None);
        }

        if let Some(bus) = device.bus() {
            match self.bus.as_ref() {
                Some(required) if !Arc::ptr_eq(required, bus) => return Ok(None),
                None => return Ok(None),
                _ => {}
            }
            let _bus = super::bus::pin(bus)?;
            if let Some(result) = bus.match_device(device, self) {
                let score = result?;
                return Ok((score > 0).then_some(MatchResult {
                    data: 0,
                    score: score + self.priority,
                }));
            }
        } else if self.bus.is_some() {
            return Ok(None);
        }

        Ok(match_table::best(&self.matches, device).map(|mut result| {
            result.score += self.priority;
            result
        }))
    }

    /// Invokes the driver's bind callback with the match-table payload.
    pub(super) fn probe(&self, device: &Arc<Device>, match_data: usize) -> Result<()> {
        let handle = super::obj::handle(device);
        // SAFETY: registration validated the callback, and the handle addresses
        // a live device that the probe engine keeps alive across the call.
        let status = unsafe { (self.ops.probe)(self.ops.context, handle, match_data) };
        error::from_status(status)
    }

    /// Invokes checked removal when available and otherwise uses the legacy callback.
    pub(super) fn remove(&self, device: &Arc<Device>) -> Result<()> {
        let handle = super::obj::handle(device);
        if let Some(callback) = self.ops.try_remove {
            // SAFETY: registration pins callback code and the device binding
            // exclusively owns this removal transaction until it returns.
            return error::from_status(unsafe { callback(self.ops.context, handle) });
        }

        if let Some(callback) = self.ops.remove {
            // SAFETY: the legacy callback guarantees complete disconnection.
            unsafe { callback(self.ops.context, handle) };
        }
        Ok(())
    }

    /// Counts a successful probe before the device enters the bound state.
    pub(super) fn note_bound(&self) {
        self.bound.fetch_add(1, Ordering::AcqRel);
    }

    /// Releases the binding count after a device has detached.
    pub(super) fn note_unbound(&self) {
        let previous = self.bound.fetch_sub(1, Ordering::Release);
        debug_assert!(previous != 0, "driver: bound count underflow");
    }

    /// Pins the module owning this driver across a callback.
    pub(super) fn pin(&self, allow_unloading: bool) -> Result<module::ModuleGuard> {
        module::pin_owner(self.owner.as_ref(), allow_unloading)
    }
}

/// Guard that keeps unregister from racing a pending binding transition.
pub(super) struct ProbeActivity<'a>(
    /// Driver whose admitted probe count is held by this guard.
    &'a Driver,
);

impl Drop for ProbeActivity<'_> {
    /// Ends the binding transaction and permits a later unregister.
    fn drop(&mut self) {
        let mut probes = self.0.probes.lock();
        *probes = probes
            .checked_sub(1)
            .expect("driver probe activity underflow");
    }
}

/// Description supplied when registering a driver.
pub struct Registration {
    /// Driver name, unique among registered drivers.
    pub name: Box<str>,
    /// Bus this driver binds on, or `None` to match bus-less devices.
    pub bus: Option<Arc<Bus>>,
    /// Score added to every successful match, used to order competing drivers.
    pub priority: i32,
    /// Match table describing the hardware this driver supports.
    pub matches: Box<[MatchEntry]>,
    /// Driver callbacks.
    pub ops: DriverOps,
}

/// Driver list from which the probe engine selects candidates.
struct Registry {
    /// Live registrations eligible for new binding attempts.
    drivers: Mutex<Vec<Arc<Driver>>>,
}

/// Driver registry established before the first device probe.
static REGISTRY: Once<Registry> = Once::new();

/// Initializes the empty list of drivers eligible for matching.
pub(crate) fn init() {
    REGISTRY.call_once(|| Registry {
        drivers: Mutex::new(Vec::new()),
    });
}

/// Returns the initialized driver registry.
fn registry() -> Result<&'static Registry> {
    REGISTRY.get().ok_or(Error::NotInitialized)
}

/// Registers a driver and immediately offers it every unbound device.
///
/// # Safety
///
/// Every callback in `registration.ops` must follow the driver ABI and stay
/// executable until the driver is unregistered.
pub unsafe fn register(
    owner: Option<&Arc<Module>>,
    registration: Registration,
) -> Result<Arc<Driver>> {
    let _owner = module::pin_owner(owner, false)?;
    let bus_attachment = registration
        .bus
        .as_ref()
        .map(|bus| bus.attach(owner))
        .transpose()?;

    if registration.name.is_empty() || registration.name.len() > MAX_NAME {
        return Err(Error::InvalidArgument);
    }
    if registration.ops.remove.is_some() && registration.ops.try_remove.is_some() {
        return Err(Error::InvalidArgument);
    }
    match_table::validate(&registration.matches)?;

    let registry = registry()?;
    let mut drivers = registry.drivers.lock();
    if drivers
        .iter()
        .any(|driver| driver.name == registration.name)
    {
        return Err(Error::AlreadyExists);
    }
    let header = ObjHeader::new();
    let driver = Arc::new(Driver {
        header,
        name: registration.name,
        owner: owner.cloned(),
        bus: registration.bus,
        bus_attachment: Mutex::new(bus_attachment),
        priority: registration.priority,
        matches: registration.matches,
        ops: registration.ops,
        bound: AtomicU64::new(0),
        probes: Mutex::new(0),
    });
    drivers.push(driver.clone());
    drop(drivers);

    super::probe::offer_driver(&driver);
    Ok(driver)
}

/// Unregisters a driver, unbinding every device it claimed.
pub fn unregister(driver: &Arc<Driver>) -> Result<()> {
    let registry = registry()?;
    // Claim the driver out of the match registry while holding the registry
    // lock, so no concurrent evaluation can select it between the detach and
    // the final unregister. A rescan holding an older snapshot still sees the
    // Removing state and declines through `evaluate`.
    {
        let probes = driver.probes.lock();
        let mut drivers = registry.drivers.lock();
        if !drivers.iter().any(|entry| Arc::ptr_eq(entry, driver)) {
            return if driver.header.state() == ObjState::Removing {
                Err(Error::Busy)
            } else {
                Ok(())
            };
        }
        if *probes != 0 {
            return Err(Error::Busy);
        }
        driver.header.set_state(ObjState::Removing);
        drivers.retain(|entry| !Arc::ptr_eq(entry, driver));
    }

    let result = super::probe::detach_driver(driver);
    if result.is_err() || driver.bound_count() != 0 {
        // Busy resources retain their binding and the caller's registration
        // receipt. Devices already detached remain available for reprobe.
        let _probes = driver.probes.lock();
        driver.header.set_state(ObjState::Live);
        registry.drivers.lock().push(driver.clone());
        return result.and(Err(Error::Busy));
    }

    driver.header.poison();
    let attachment = driver.bus_attachment.lock().take();
    drop(attachment);
    super::probe::retrigger();
    Ok(())
}

/// Returns every registered driver.
pub(super) fn all() -> Vec<Arc<Driver>> {
    registry()
        .map(|registry| registry.drivers.lock().clone())
        .unwrap_or_default()
}

/// Withdraws the registrations still owned by a module after its exit callback.
pub(super) fn remove_module_drivers(module: &Arc<Module>) -> Result<()> {
    for driver in owned(module) {
        unregister(&driver)?;
    }
    Ok(())
}

/// Copies a module's driver references so teardown can run outside the registry lock.
fn owned(module: &Arc<Module>) -> Vec<Arc<Driver>> {
    all()
        .into_iter()
        .filter(|driver| {
            driver
                .owner
                .as_ref()
                .is_some_and(|owner| Arc::ptr_eq(owner, module))
        })
        .collect()
}

/// Creates a registration description from raw parts.
pub fn registration(
    name: &str,
    bus: Option<Arc<Bus>>,
    priority: i32,
    matches: Vec<MatchEntry>,
    ops: DriverOps,
) -> Result<Registration> {
    Ok(Registration {
        name: String::from(name).into_boxed_str(),
        bus,
        priority,
        matches: match_table::build(matches)?,
        ops,
    })
}

/// Unbinds module-owned drivers while leaving their handles available to exit.
pub(super) fn detach_module_drivers(module: &Arc<Module>) -> Result<()> {
    for driver in owned(module) {
        super::probe::detach_driver(&driver)?;
    }
    Ok(())
}
