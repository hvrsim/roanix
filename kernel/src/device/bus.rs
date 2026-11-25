//! Registration and lifecycle of device buses.
//!
//! A bus describes how a family of devices is enumerated, addressed, and
//! interrupted. Driver modules register buses such as PCI or USB, and the
//! kernel registers the built-in platform bus during startup.
//!
//! The probe engine consults the bus when matching, before probing, and during
//! cleanup. A bus can also provide DMA address translation. Attachments keep
//! the registration alive for devices and drivers. Unregister checks those
//! attachments under the same lock used to admit new ones.

use alloc::{boxed::Box, string::String, sync::Arc, vec::Vec};
use core::ffi::c_void;

use crate::sys::sync::{Mutex, Once};

use super::{
    driver::Driver,
    error::{Error, Result},
    module::{self, Module},
    obj::{ObjHeader, framework_object},
    tree::Device,
};

/// Maximum bus-name length in bytes.
pub const MAX_NAME: usize = 64;

/// Scores a driver against a device, overriding table matching.
///
/// A positive return value is a match score, zero means no match, and a
/// negative value is a status.
pub type MatchFn =
    unsafe extern "C" fn(context: *mut c_void, device: *const c_void, driver: *const c_void) -> i32;
/// Prepares a device before its driver probes.
pub type PrepareFn = unsafe extern "C" fn(context: *mut c_void, device: *const c_void) -> i32;
/// Releases bus state after a driver has been removed.
pub type CleanupFn = unsafe extern "C" fn(context: *mut c_void, device: *const c_void);

/// Callbacks a bus may implement.
#[derive(Default)]
pub struct BusOps {
    /// Optional replacement for match-table scoring.
    pub match_device: Option<MatchFn>,
    /// Optional pre-probe hook.
    pub prepare: Option<PrepareFn>,
    /// Optional post-remove hook.
    pub cleanup: Option<CleanupFn>,
    /// Context passed to every callback.
    pub context: *mut c_void,
}

/// A registered bus type.
#[repr(C)]
pub struct Bus {
    /// ABI identity and lifecycle of the registered bus.
    header: ObjHeader,
    /// Unique lookup name in the bus registry.
    name: Box<str>,
    /// Module that supplies the callbacks, when the bus is module-backed.
    owner: Option<Arc<Module>>,
    /// Immutable match, prepare, and cleanup callbacks.
    ops: BusOps,
    /// Protects the DMA table and attachment admission.
    state: Mutex<BusState>,
}

/// DMA configuration and attachment counts guarded by the bus lock.
struct BusState {
    /// Optional DMA translation table installed by the bus provider.
    dma_ops: *const c_void,
    /// Admitted attachment count. `None` closes admission during unregister.
    users: Option<usize>,
}

framework_object!(Bus);

// SAFETY: callbacks and context remain valid while the owning module is
// resident. Device bindings retain the owner through dependencies, and
// kernel consumers use a module lease. Callback paths also pin the owner.
unsafe impl Send for Bus {}

// SAFETY: the framework serializes bus registration, and callbacks are
// required by the ABI to tolerate concurrent invocation.
unsafe impl Sync for Bus {}

/// Holds bus registration open until a device or driver finishes detaching.
pub(super) struct Attachment {
    /// Bus whose registered lifetime this attachment retains.
    bus: Arc<Bus>,
    /// Keeps a module-backed bus resident for a kernel consumer.
    _lease: Option<module::ModuleLease>,
}

impl Drop for Attachment {
    /// Releases an admitted user under the same lock as bus removal.
    fn drop(&mut self) {
        let mut state = self.bus.state.lock();
        let count = state.users.as_mut().expect("bus retired with users");
        *count -= 1;
    }
}

impl Bus {
    /// Returns the registered name of the bus.
    pub(super) fn name(&self) -> &str {
        &self.name
    }

    /// Admits an attachment under the same lock used by unregister.
    pub(super) fn attach(self: &Arc<Self>, owner: Option<&Arc<Module>>) -> Result<Attachment> {
        let _provider = pin(self)?;
        let lease = if owner.is_none() {
            self.owner().map(module::lease).transpose()?
        } else {
            None
        };

        let mut state = self.state.lock();
        let count = state.users.as_mut().ok_or(Error::NoDevice)?;
        *count = count.checked_add(1).ok_or(Error::NoSpace)?;
        Ok(Attachment {
            bus: self.clone(),
            _lease: lease,
        })
    }

    /// Returns the module that registered this bus.
    pub fn owner(&self) -> Option<&Arc<Module>> {
        self.owner.as_ref()
    }

    /// Runs a DMA translation while retaining both the bus and its module.
    ///
    /// The callback runs outside the bus lock, so it can use driver APIs.
    pub(super) fn with_dma_ops<R>(
        self: &Arc<Self>,
        translate: impl FnOnce(*const c_void) -> R,
    ) -> Result<Option<R>> {
        let (ops, _use) = {
            let mut state = self.state.lock();
            let ops = state.dma_ops;
            if ops.is_null() {
                return Ok(None);
            }
            let users = state.users.as_mut().ok_or(Error::NoDevice)?;
            *users = users.checked_add(1).ok_or(Error::NoSpace)?;
            (
                ops,
                Attachment {
                    bus: self.clone(),
                    _lease: None,
                },
            )
        };

        let _provider = pin(self)?;
        Ok(Some(translate(ops)))
    }

    /// Installs a DMA operation table for devices on this bus.
    ///
    /// # Safety
    ///
    /// `ops` must address an immutable table following the DMA operation ABI
    /// and must stay valid until the bus is unregistered.
    pub unsafe fn set_dma_ops(&self, ops: *const c_void) -> Result<()> {
        let mut state = self.state.lock();
        if state.users.is_none() {
            return Err(Error::NoDevice);
        }

        state.dma_ops = ops;
        Ok(())
    }

    /// Scores `driver` against `device` using the bus override, if any.
    ///
    /// Returns `None` when the bus has no override and table matching applies.
    pub(super) fn match_device(
        &self,
        device: &Arc<Device>,
        driver: &Arc<Driver>,
    ) -> Option<Result<i32>> {
        let callback = self.ops.match_device?;
        let device_handle = super::obj::handle(device);
        let driver_handle = super::obj::handle(driver);
        // SAFETY: registration validated the callback, and both handles address
        // live objects that the caller keeps alive across the call.
        let score = unsafe { callback(self.ops.context, device_handle, driver_handle) };
        Some(if score < 0 {
            Err(Error::from_status(score))
        } else {
            Ok(score)
        })
    }

    /// Runs the bus setup hook before invoking the driver's probe.
    pub(super) fn prepare(&self, device: &Arc<Device>) -> Result<()> {
        let Some(callback) = self.ops.prepare else {
            return Ok(());
        };

        let handle = super::obj::handle(device);
        // SAFETY: registration validated the callback and the handle addresses
        // a live device for the duration of the call.
        super::error::from_status(unsafe { callback(self.ops.context, handle) })
    }

    /// Releases bus setup after a driver detaches or its probe fails.
    pub(super) fn cleanup(&self, device: &Arc<Device>) {
        let Some(callback) = self.ops.cleanup else {
            return;
        };

        let handle = super::obj::handle(device);
        // SAFETY: registration validated the callback and the handle addresses
        // a live device for the duration of the call.
        unsafe { callback(self.ops.context, handle) };
    }
}

/// Named buses available to devices and driver registrations.
struct Registry {
    /// Live bus registrations, with names unique under this lock.
    buses: Mutex<Vec<Arc<Bus>>>,
}

/// Bus registry initialized before the built-in platform bus is published.
static REGISTRY: Once<Registry> = Once::new();

/// Initializes the empty bus registry during device startup.
pub(crate) fn init() {
    REGISTRY.call_once(|| Registry {
        buses: Mutex::new(Vec::new()),
    });
}

/// Returns the bus registry once device startup has initialized it.
fn registry() -> Result<&'static Registry> {
    REGISTRY.get().ok_or(Error::NotInitialized)
}

/// Registers a bus type.
///
/// # Safety
///
/// Every callback in `ops` must follow the bus ABI and stay executable until
/// the bus is unregistered.
pub unsafe fn register(owner: Option<&Arc<Module>>, name: &str, ops: BusOps) -> Result<Arc<Bus>> {
    let _owner = module::pin_owner(owner, false)?;
    if name.is_empty() || name.len() > MAX_NAME {
        return Err(Error::InvalidArgument);
    }

    let registry = registry()?;
    let mut buses = registry.buses.lock();
    if buses.iter().any(|bus| &*bus.name == name) {
        return Err(Error::AlreadyExists);
    }

    let header = ObjHeader::new();
    let bus = Arc::new(Bus {
        header,
        name: String::from(name).into_boxed_str(),
        owner: owner.cloned(),
        ops,
        state: Mutex::new(BusState {
            dma_ops: core::ptr::null(),
            users: Some(0),
        }),
    });

    buses.push(bus.clone());
    drop(buses);
    super::probe::retrigger();
    Ok(bus)
}

/// Unregisters a bus once no device is attached to it.
pub fn unregister(bus: &Arc<Bus>) -> Result<()> {
    {
        let mut state = bus.state.lock();
        match state.users {
            Some(0) => state.users = None,
            Some(_) => return Err(Error::Busy),
            None => return Err(Error::NoDevice),
        }
    }

    bus.header.set_state(super::obj::ObjState::Removing);
    if let Ok(registry) = registry() {
        registry
            .buses
            .lock()
            .retain(|entry| !Arc::ptr_eq(entry, bus));
    }
    bus.header.poison();
    Ok(())
}

/// Returns a registered bus by name.
pub fn find(name: &str) -> Result<Arc<Bus>> {
    registry()?
        .buses
        .lock()
        .iter()
        .find(|bus| &*bus.name == name)
        .cloned()
        .ok_or(Error::NotFound)
}

/// Withdraws a module's buses after their attachments have drained.
pub(super) fn remove_module_buses(module: &Arc<Module>) -> Result<()> {
    let registry = registry()?;
    let owned: Vec<Arc<Bus>> = registry
        .buses
        .lock()
        .iter()
        .filter(|bus| {
            bus.owner
                .as_ref()
                .is_some_and(|owner| Arc::ptr_eq(owner, module))
        })
        .cloned()
        .collect();
    for bus in owned {
        unregister(&bus)?;
    }
    Ok(())
}

/// Pins the module owning `bus` across a bus callback.
pub(super) fn pin(bus: &Arc<Bus>) -> Result<module::ModuleGuard> {
    module::pin_owner(bus.owner.as_ref(), false)
}
