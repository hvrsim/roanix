//! Published interfaces and the bindings that connect drivers to each other.
//!
//! An interface is a versioned operation table published by a provider.
//!
//! Two scopes exist. A *global* interface is a system-wide service such as a
//! block layer or a display core. A *device* interface describes a capability
//! of one device, such as the configuration accessor of a PCI bridge. Neither
//! scope requires the consumer to be a descendant of the provider, so a driver
//! can combine services from anywhere in the system.
//!
//! Binding resolves the name and version and keeps the provider resident.
//! Subsequent calls go through the retained operation table directly.
//! Withdrawal closes binding admission before checking for concurrent
//! bindings. The last binding must be released before the provider can retire.

use alloc::{
    boxed::Box,
    collections::BTreeMap,
    sync::{Arc, Weak},
    vec::Vec,
};
use core::{
    ffi::c_void,
    sync::atomic::{AtomicBool, AtomicU64, Ordering},
};

use crate::sys::sync::{Mutex, Once};

use super::{
    driver::Driver,
    error::{Error, Result},
    module::Module,
    obj::{ObjHeader, framework_object},
    tree::Device,
};

/// Maximum interface-name length in bytes.
pub const MAX_NAME: usize = 128;

/// Interface behaviour flags.
pub mod flags {
    /// Only one provider may publish this name at a time.
    pub const SINGLETON: u32 = 1 << 3;
}

/// A versioned operation table published by a module.
#[repr(C)]
pub struct Interface {
    /// ABI identity and lifecycle of this publication.
    header: ObjHeader,
    /// Name consumers use to discover the interface.
    name: Box<str>,
    /// Operation-table revision used when negotiating a binding.
    version: u32,
    /// Publication options such as singleton admission.
    flags: u32,
    /// Immutable pointer to the provider's callback table.
    ops: *const c_void,
    /// Size of the operation table in bytes.
    ops_size: usize,
    /// Opaque pointer passed back to the provider's callbacks.
    context: *mut c_void,
    /// Module responsible for the table and context.
    owner: Option<Arc<Module>>,
    /// Device providing this capability, when scoped to a device.
    device: Option<Weak<Device>>,
    /// Binding whose lifetime owns a driver-scoped capability.
    driver: Option<Weak<Driver>>,
    /// Admission gate set before withdrawal checks for concurrent bindings.
    revoked: AtomicBool,
    /// Number of admitted bindings that currently retain this interface.
    binds: AtomicU64,
}

framework_object!(Interface);

// SAFETY: publication requires the operation table to stay immutable and
// executable until the interface is withdrawn, and bindings keep the providing
// module loaded for as long as any consumer holds the table.
unsafe impl Send for Interface {}

// SAFETY: the table and context pointers are immutable after publication.
// The provider is responsible for synchronizing access through its callbacks.
unsafe impl Sync for Interface {}

impl Interface {
    /// Returns the published name.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Returns the provider's implementation version.
    pub const fn version(&self) -> u32 {
        self.version
    }

    /// Returns the declared behaviour flags.
    pub const fn flags(&self) -> u32 {
        self.flags
    }

    /// Returns the immutable operation table.
    pub const fn ops(&self) -> *const c_void {
        self.ops
    }

    /// Returns the operation-table size in bytes.
    pub const fn ops_size(&self) -> usize {
        self.ops_size
    }

    /// Returns the provider-defined call context.
    pub const fn context(&self) -> *mut c_void {
        self.context
    }

    /// Returns the device this interface describes, if it is device-scoped.
    pub fn device(&self) -> Option<Arc<Device>> {
        self.device.as_ref().and_then(Weak::upgrade)
    }

    /// Driver-scoped publications retire with this binding, independently of
    /// whether the publisher's code lives in a module or in the kernel.
    pub(super) fn belongs_to(&self, driver: &Arc<Driver>) -> bool {
        self.driver
            .as_ref()
            .is_some_and(|owner| Weak::ptr_eq(owner, &Arc::downgrade(driver)))
    }

    /// Reports whether admission requires a successfully bound driver.
    pub(super) fn is_driver_scoped(&self) -> bool {
        self.driver.is_some()
    }

    /// Revalidate the captured binding at device publication, after any
    /// concurrent unbind/rebind that occurred while constructing metadata.
    pub(super) fn binding_matches(&self, current: Option<&Arc<Driver>>) -> bool {
        self.driver.as_ref().is_none_or(|owner| {
            current.is_some_and(|driver| Weak::ptr_eq(owner, &Arc::downgrade(driver)))
        })
    }

    /// Returns whether the interface is still usable.
    pub fn is_live(&self) -> bool {
        !self.revoked.load(Ordering::SeqCst)
    }

    /// Orders admission against withdrawal across the binding/revocation atomics.
    pub(super) fn admit(&self) -> Result<()> {
        self.binds
            .try_update(Ordering::SeqCst, Ordering::SeqCst, |count| {
                count.checked_add(1)
            })
            .map_err(|_| Error::NoSpace)?;
        if !self.is_live() {
            self.binds.fetch_sub(1, Ordering::Release);
            return Err(Error::NoDevice);
        }
        Ok(())
    }

    /// Returns the number of active bindings.
    pub fn bind_count(&self) -> u64 {
        self.binds.load(Ordering::Acquire)
    }
}

/// Description supplied when publishing an interface.
pub struct Publication {
    /// Interface name, such as `roanix.block`.
    pub name: Box<str>,
    /// Service revision. Consumers request a supported inclusive range. Legacy
    /// bindings assume compatibility with every revision above their minimum.
    pub version: u32,
    /// Behaviour flags drawn from [`flags`].
    pub flags: u32,
    /// Immutable operation table.
    pub ops: *const c_void,
    /// Operation-table size used for forward-compatible extension.
    pub ops_size: usize,
    /// Provider-defined context passed back to every operation.
    pub context: *mut c_void,
}

/// An active binding to a published interface.
///
/// Dropping the reference releases the provider's module dependency, so a
/// consumer must keep it for as long as it uses the operation table.
pub struct InterfaceRef {
    /// Publication and operation table retained by this binding.
    interface: Arc<Interface>,
    /// Module whose dependency on the provider is released on drop.
    consumer: Option<Arc<Module>>,
    /// Protects a module provider when the consumer is kernel code.
    _provider_lease: Option<super::module::ModuleLease>,
}

impl InterfaceRef {
    /// Returns the bound interface.
    pub fn interface(&self) -> &Arc<Interface> {
        &self.interface
    }

    /// Returns the operation table and provider context.
    pub fn ops(&self) -> (*const c_void, *mut c_void) {
        (self.interface.ops, self.interface.context)
    }
}

impl Drop for InterfaceRef {
    /// Releases the binding count and removes the consumer's dependency edge.
    fn drop(&mut self) {
        self.interface.binds.fetch_sub(1, Ordering::Release);
        super::module::unlink(self.consumer.as_ref(), self.interface.owner.as_ref());
    }
}

/// Name-indexed registry for system-wide publications.
struct Registry {
    /// Global providers grouped by name for version selection.
    global: Mutex<BTreeMap<Box<str>, Vec<Arc<Interface>>>>,
}

/// System-wide interface registry installed before driver publication.
static REGISTRY: Once<Registry> = Once::new();

/// Initializes the registry of system-wide providers.
pub(crate) fn init() {
    REGISTRY.call_once(|| Registry {
        global: Mutex::new(BTreeMap::new()),
    });
}

/// Returns the initialized registry of global publications.
fn registry() -> Result<&'static Registry> {
    REGISTRY.get().ok_or(Error::NotInitialized)
}

/// Checks the name and operation-table prefix before publication.
fn validate(publication: &Publication) -> Result<()> {
    if publication.name.is_empty() || publication.name.len() > MAX_NAME {
        return Err(Error::InvalidArgument);
    }

    if publication.ops.is_null() || publication.ops_size == 0 {
        return Err(Error::InvalidArgument);
    }
    Ok(())
}

/// Publishes a system-wide interface.
///
/// # Safety
///
/// `publication.ops` must address an immutable table of at least `ops_size`
/// bytes whose function pointers follow the ABI named by `publication.name`,
/// and it must stay valid until the interface is withdrawn.
pub unsafe fn publish_global(
    owner: Option<&Arc<Module>>,
    publication: Publication,
) -> Result<Arc<Interface>> {
    let _owner = super::module::pin_owner(owner, false)?;
    validate(&publication)?;
    let registry = registry()?;
    let mut global = registry.global.lock();
    let entries = global.entry(publication.name.clone()).or_default();
    if publication.flags & flags::SINGLETON != 0 && entries.iter().any(|entry| entry.is_live()) {
        return Err(Error::AlreadyExists);
    }

    let header = ObjHeader::new();
    let interface = Arc::new(Interface {
        header,
        name: publication.name,
        version: publication.version,
        flags: publication.flags,
        ops: publication.ops,
        ops_size: publication.ops_size,
        context: publication.context,
        owner: owner.cloned(),
        device: None,
        driver: None,
        revoked: AtomicBool::new(false),
        binds: AtomicU64::new(0),
    });

    entries.push(interface.clone());
    drop(global);
    super::probe::retrigger();
    Ok(interface)
}

/// Publishes an interface describing one device's capability.
///
/// Publications by the currently bound driver belong to that binding (matching
/// its module owner, or kernel ownership). They retire on unbind. Capabilities
/// published independently of a binding remain until explicit withdrawal or
/// device removal. Retained bindings can reject either lifetime's destruction.
///
/// # Safety
///
/// The same requirements as [`publish_global`] apply.
pub unsafe fn publish_device(
    owner: Option<&Arc<Module>>,
    device: &Arc<Device>,
    publication: Publication,
) -> Result<Arc<Interface>> {
    let _owner = super::module::pin_owner(owner, false)?;
    validate(&publication)?;
    let driver = device
        .driver()
        .filter(|driver| match (owner, driver.owner()) {
            (Some(owner), Some(provider)) => Arc::ptr_eq(owner, provider),
            (None, None) => true,
            _ => false,
        });

    let header = ObjHeader::new();
    let interface = Arc::new(Interface {
        header,
        name: publication.name,
        version: publication.version,
        flags: publication.flags,
        ops: publication.ops,
        ops_size: publication.ops_size,
        context: publication.context,
        owner: owner.cloned(),
        device: Some(Arc::downgrade(device)),
        driver: driver.as_ref().map(Arc::downgrade),
        revoked: AtomicBool::new(false),
        binds: AtomicU64::new(0),
    });

    if let Err(error) = device.attach_interface(interface.clone()) {
        interface.header.poison();
        return Err(error);
    }
    super::probe::retrigger();
    Ok(interface)
}

/// Withdraws an interface once no consumer is bound to it.
pub fn withdraw(interface: &Arc<Interface>) -> Result<()> {
    if interface.binds.load(Ordering::SeqCst) != 0 {
        return Err(Error::Busy);
    }

    if interface
        .revoked
        .compare_exchange(false, true, Ordering::SeqCst, Ordering::SeqCst)
        .is_err()
    {
        return Err(Error::NotFound);
    }

    interface.header.set_state(super::obj::ObjState::Removing);
    if interface.binds.load(Ordering::SeqCst) != 0 {
        interface.revoked.store(false, Ordering::SeqCst);
        interface.header.set_state(super::obj::ObjState::Live);
        return Err(Error::Busy);
    }

    detach(interface);
    interface.header.poison();
    Ok(())
}

/// Removes a revoked publication from its device or global registry.
fn detach(interface: &Arc<Interface>) {
    if let Some(device) = interface.device() {
        device.detach_interface(interface);
        return;
    }

    let Ok(registry) = registry() else {
        return;
    };
    let mut global = registry.global.lock();
    if let Some(entries) = global.get_mut(&interface.name) {
        entries.retain(|entry| !Arc::ptr_eq(entry, interface));
        if entries.is_empty() {
            global.remove(&interface.name);
        }
    }
}

/// Retains the provider and admits a binding, undoing the dependency if admission fails.
fn attach_ref(consumer: Option<&Arc<Module>>, interface: Arc<Interface>) -> Result<InterfaceRef> {
    let provider_lease = if consumer.is_none() {
        interface
            .owner
            .as_ref()
            .map(super::module::lease)
            .transpose()?
    } else {
        None
    };

    super::module::link(consumer, interface.owner.as_ref())?;
    let admitted = match interface.device.as_ref() {
        Some(device) => device
            .upgrade()
            .ok_or(Error::NoDevice)
            .and_then(|device| device.admit_interface(&interface)),
        None => interface.admit(),
    };
    if let Err(error) = admitted {
        super::module::unlink(consumer, interface.owner.as_ref());
        return Err(error);
    }

    Ok(InterfaceRef {
        interface,
        consumer: consumer.cloned(),
        _provider_lease: provider_lease,
    })
}

/// Binds to a system-wide interface.
///
/// Returns [`Error::Deferred`] when no compatible provider is loaded yet, which
/// lets a probing driver be retried once one appears.
pub fn bind_global(
    consumer: Option<&Arc<Module>>,
    name: &str,
    min_version: u32,
) -> Result<InterfaceRef> {
    bind_global_range(consumer, name, min_version, u32::MAX)
}

/// Binds to the newest provider within an inclusive, supported version range.
/// Versions outside the range may have incompatible table layouts.
pub fn bind_global_range(
    consumer: Option<&Arc<Module>>,
    name: &str,
    min_version: u32,
    max_version: u32,
) -> Result<InterfaceRef> {
    if min_version > max_version {
        return Err(Error::InvalidArgument);
    }

    let registry = registry()?;
    let candidate = {
        let global = registry.global.lock();
        global.get(name).and_then(|entries| {
            entries
                .iter()
                .filter(|entry| {
                    entry.is_live() && (min_version..=max_version).contains(&entry.version)
                })
                .max_by_key(|entry| entry.version)
                .cloned()
        })
    };
    let Some(interface) = candidate else {
        return Err(Error::Deferred);
    };
    attach_ref(consumer, interface)
}

/// Binds to an interface published by `device`.
pub fn bind_device(
    consumer: Option<&Arc<Module>>,
    device: &Arc<Device>,
    name: &str,
    min_version: u32,
) -> Result<InterfaceRef> {
    let Some(interface) = device.find_interface(name, min_version) else {
        return Err(Error::Deferred);
    };
    attach_ref(consumer, interface)
}

/// Binds to an interface published by `device` or any of its ancestors.
///
/// This walks the device tree upward and is how a child device reaches the
/// services of the bridge or controller it sits behind.
pub fn bind_ancestor(
    consumer: Option<&Arc<Module>>,
    device: &Arc<Device>,
    name: &str,
    min_version: u32,
) -> Result<InterfaceRef> {
    let mut current = Some(device.clone());
    while let Some(node) = current {
        if let Some(interface) = node.find_interface(name, min_version) {
            return attach_ref(consumer, interface);
        }
        current = node.parent();
    }
    Err(Error::Deferred)
}

/// Returns every live provider of a global interface name.
pub fn enumerate(name: &str, min_version: u32) -> Result<Vec<Arc<Interface>>> {
    Ok(registry()?
        .global
        .lock()
        .get(name)
        .map(|entries| {
            entries
                .iter()
                .filter(|entry| entry.is_live() && entry.version >= min_version)
                .cloned()
                .collect()
        })
        .unwrap_or_default())
}

/// Returns whether a compatible global provider exists.
pub fn available(name: &str, min_version: u32) -> bool {
    registry().is_ok_and(|registry| {
        registry.global.lock().get(name).is_some_and(|entries| {
            entries
                .iter()
                .any(|entry| entry.is_live() && entry.version >= min_version)
        })
    })
}

/// Withdraws the remaining global services published by a departing module.
pub(super) fn remove_module_interfaces(module: &Arc<Module>) -> Result<()> {
    let registry = registry()?;
    let owned: Vec<Arc<Interface>> = registry
        .global
        .lock()
        .values()
        .flatten()
        .filter(|interface| {
            interface
                .owner
                .as_ref()
                .is_some_and(|owner| Arc::ptr_eq(owner, module))
        })
        .cloned()
        .collect();
    for interface in owned {
        withdraw(&interface)?;
    }
    Ok(())
}
