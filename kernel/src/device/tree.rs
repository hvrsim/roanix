//! The device tree.
//!
//! Any published node can own children. A PCI bridge, USB hub, or I2C
//! controller uses the same node structure as its children. Each child
//! references the [`Bus`] that supplies its matching and resource operations.
//!
//! Devices are built in two phases. [`DeviceBuilder`] collects the name,
//! firmware description, properties, and hardware resources. [`add`] publishes
//! the result. After publication the descriptive state is immutable, so drivers
//! read properties and resources without taking any lock.

use alloc::{
    boxed::Box,
    format,
    string::String,
    sync::{Arc, Weak},
    vec::Vec,
};
use core::sync::atomic::{AtomicU32, AtomicU64, AtomicUsize, Ordering};

use crate::sys::sync::{Mutex, Once};

use super::{
    bus::{Attachment, Bus},
    driver::Driver,
    error::{Error, Result},
    iface::Interface,
    irq::IrqDomain,
    module::{self, Module},
    name::Name,
    obj::{ObjHeader, framework_object},
    property::{PropValue, Properties, PropertyBuilder},
    resource::{self, Resource},
};

/// Maximum device-name length in bytes.
pub const MAX_NAME: usize = 96;

/// Immutable USB interface metadata exposed to userspace.
#[derive(Clone, Copy)]
pub(crate) struct UsbInterface {
    pub(crate) id: u64,
    pub(crate) class: u32,
}

static USB_GENERATION: AtomicU64 = AtomicU64::new(0);

/// Version of the USB portion of the sysfs tree.
pub(crate) fn usb_generation() -> u64 {
    USB_GENERATION.load(Ordering::Acquire)
}

/// Returns the published USB interfaces, including those awaiting a driver.
pub(crate) fn usb_interfaces() -> Vec<UsbInterface> {
    let mut interfaces = Vec::new();
    for_each(|device| interfaces.extend(device.usb_interface()));
    interfaces
}

/// Device lifecycle state.
pub mod state {
    /// Published and waiting for a driver.
    ///
    /// Devices are born directly in this state. There is no unpublished
    /// device state because `add` constructs and publishes atomically.
    pub const UNBOUND: u32 = 1;
    /// A driver's probe callback is running.
    pub const PROBING: u32 = 2;
    /// A driver has claimed the device.
    pub const BOUND: u32 = 3;
    /// Probing was deferred until a prerequisite appears.
    pub const DEFERRED: u32 = 4;
    /// The device is being removed.
    pub const REMOVING: u32 = 5;
    /// The device has been removed.
    pub const DEAD: u32 = 6;
}

/// Back-reference to the firmware entry that described a device.
#[derive(Clone, Copy)]
pub struct FirmwareNode {
    /// Firmware format reported by the enumerator.
    pub kind: u32,
    /// Provider-defined identifier within that format.
    pub token: u64,
}

/// An interrupt line described by firmware but not yet routed.
pub struct DeviceIrq {
    /// Resolved domain and lock that serializes mapping and withdrawal.
    domain: Mutex<Option<Arc<IrqDomain>>>,
    /// Records that the builder supplied a domain rather than discovering one from firmware.
    explicit_domain: bool,
    /// Firmware controller identifier used to resolve this interrupt.
    firmware_parent: Option<u32>,
    /// Raw specifier cells passed to an interrupt-domain translator.
    cells: Box<[u32]>,
    /// Resolved virtual interrupt number, with zero indicating no mapping.
    virq: AtomicU32,
}

impl DeviceIrq {
    /// Firmware controller identity retained independently for each specifier.
    pub fn firmware_parent(&self) -> Option<u32> {
        self.firmware_parent
    }

    /// Returns the raw firmware specifier cells.
    pub fn cells(&self) -> &[u32] {
        &self.cells
    }

    /// Returns the resolved virtual interrupt number, if any.
    pub fn virq(&self) -> Option<u32> {
        match self.virq.load(Ordering::Acquire) {
            0 => None,
            value => Some(value),
        }
    }

    /// Publishes a new virtual interrupt number or resets the cache to zero.
    pub(crate) fn set_virq(&self, virq: u32) {
        self.virq.store(virq, Ordering::Release);
    }

    /// Locks the resolution so mapping and teardown share the same domain.
    pub(crate) fn resolution(&self) -> crate::sys::sync::MutexGuard<'_, Option<Arc<IrqDomain>>> {
        self.domain.lock()
    }

    /// Reports whether the builder selected the domain directly.
    pub(crate) fn has_explicit_domain(&self) -> bool {
        self.explicit_domain
    }
}

/// Mutable topology and interface publication protected by the device lock.
struct DeviceInner {
    /// Published descendants immediately below this device.
    children: Vec<Arc<Device>>,
    /// Selected driver during probe and after a successful binding.
    driver: Option<Arc<Driver>>,
    /// Published services supplied by the device owner or its driver.
    interfaces: Vec<Arc<Interface>>,
}

/// A node in the device tree.
#[repr(C)]
pub struct Device {
    /// Stable object identity and handle visibility.
    header: ObjHeader,
    /// Device leaf name with a trailing NUL for the driver ABI.
    name: Name,
    /// Absolute framework path assembled at publication.
    path: Box<str>,
    /// Parent link that does not keep the ancestor alive.
    parent: Option<Weak<Device>>,
    /// Bus whose match and resource callbacks serve this device.
    bus: Option<Arc<Bus>>,
    /// Registration keeping the bus attached until device removal.
    bus_attachment: Mutex<Option<Attachment>>,
    /// Module that published the node and owns its lifetime.
    owner: Option<Arc<Module>>,
    /// Firmware identity supplied by the enumerator.
    fwnode: Option<FirmwareNode>,
    /// Immutable metadata from firmware and bus enumeration.
    properties: Properties,
    /// Physical resource windows described when the device is published.
    resources: Box<[Resource]>,
    /// Interrupt specifiers and their cached virtual mappings.
    irqs: Box<[DeviceIrq]>,
    /// DMA address mask used to validate bus-visible addresses.
    dma_mask: u64,
    /// Driver-owned context word cleared when the binding ends.
    drvdata: AtomicUsize,
    /// Probe and removal state used to admit operations.
    state: AtomicU32,
    /// Lock shared by child publication, binding metadata, and interface admission.
    inner: Mutex<DeviceInner>,
}

framework_object!(Device);

impl Device {
    /// Returns the device's name within its parent.
    pub fn name(&self) -> &str {
        self.name.as_str()
    }

    /// Returns the device's name as a NUL-terminated pointer for the ABI.
    pub fn name_c_ptr(&self) -> *const core::ffi::c_char {
        self.name.as_c_ptr()
    }

    /// Returns the device's absolute path in the tree.
    pub fn path(&self) -> &str {
        &self.path
    }

    /// Returns the parent device, or `None` for the tree root.
    pub fn parent(&self) -> Option<Arc<Device>> {
        self.parent.as_ref().and_then(Weak::upgrade)
    }

    /// Returns the bus this device is attached to.
    pub fn bus(&self) -> Option<&Arc<Bus>> {
        self.bus.as_ref()
    }

    fn usb_interface(&self) -> Option<UsbInterface> {
        if self.bus()?.name() != "usb" || self.properties.get("usb.interface").is_none() {
            return None;
        }
        let PropValue::U32(class) = self.properties.get("class")? else {
            return None;
        };
        Some(UsbInterface {
            id: self.header.id(),
            class: *class,
        })
    }

    /// Returns the module that created this device.
    pub fn owner(&self) -> Option<&Arc<Module>> {
        self.owner.as_ref()
    }

    /// Returns the firmware node describing this device.
    pub fn fwnode(&self) -> Option<FirmwareNode> {
        self.fwnode
    }

    /// Returns this device's immutable properties.
    pub const fn properties(&self) -> &Properties {
        &self.properties
    }

    /// Returns this device's firmware-described interrupt lines.
    pub fn irqs(&self) -> &[DeviceIrq] {
        &self.irqs
    }

    /// Returns the `index`-th resource of `kind`.
    pub fn resource(&self, kind: u32, index: usize) -> Option<&Resource> {
        resource::find(&self.resources, kind, index)
    }

    /// Returns the resource of `kind` labelled `name`.
    pub fn resource_named(&self, kind: u32, name: &str) -> Option<&Resource> {
        resource::find_named(&self.resources, kind, name)
    }

    /// Returns the addressing limit this device can reach with DMA.
    pub fn dma_mask(&self) -> u64 {
        self.dma_mask
    }

    /// Returns the driver-private instance pointer.
    ///
    /// This is an atomic load with no locking so it can be read from interrupt
    /// handlers on the hot path.
    pub fn drvdata(&self) -> usize {
        self.drvdata.load(Ordering::Acquire)
    }

    /// Stores the driver-private instance pointer.
    pub fn set_drvdata(&self, value: usize) {
        self.drvdata.store(value, Ordering::Release);
    }

    /// Returns the current lifecycle state.
    pub fn state(&self) -> u32 {
        self.state.load(Ordering::Acquire)
    }

    /// Publishes the device state and mirrors its handle visibility.
    pub(crate) fn set_state(&self, value: u32) {
        self.state.store(value, Ordering::Release);
        let object_state = match value {
            state::REMOVING => super::obj::ObjState::Removing,
            state::DEAD => super::obj::ObjState::Dead,
            _ => super::obj::ObjState::Live,
        };
        self.header.set_state(object_state);
    }

    /// Claims a lifecycle transition only if the current state still matches the expected state.
    pub(crate) fn transition(&self, from: u32, to: u32) -> bool {
        let changed = self
            .state
            .compare_exchange(from, to, Ordering::AcqRel, Ordering::Acquire)
            .is_ok();
        if changed {
            self.set_state(to);
        }
        changed
    }

    /// Returns the driver currently bound to this device.
    pub fn driver(&self) -> Option<Arc<Driver>> {
        self.inner.lock().driver.clone()
    }

    /// Updates the driver reference used by callbacks and interface checks.
    pub(crate) fn set_driver(&self, driver: Option<Arc<Driver>>) {
        self.inner.lock().driver = driver;
    }

    /// Returns this device's children.
    pub fn children(&self) -> Vec<Arc<Device>> {
        self.inner.lock().children.clone()
    }

    /// Publishes a service for the current binding after checking admission and name uniqueness.
    pub(super) fn attach_interface(&self, interface: Arc<Interface>) -> Result<()> {
        let mut inner = self.inner.lock();
        if matches!(self.state(), state::REMOVING | state::DEAD)
            || !interface.binding_matches(inner.driver.as_ref())
        {
            return Err(Error::NoDevice);
        }
        if inner
            .interfaces
            .iter()
            .any(|entry| entry.name() == interface.name() && entry.is_live())
        {
            return Err(Error::AlreadyExists);
        }
        inner.interfaces.push(interface);
        Ok(())
    }

    /// Joins interface use under the same lock that closes removal admission.
    pub(super) fn admit_interface(&self, interface: &Arc<Interface>) -> Result<()> {
        let inner = self.inner.lock();
        if !self.interface_ready(interface) {
            return Err(Error::Deferred);
        }
        if !inner
            .interfaces
            .iter()
            .any(|entry| Arc::ptr_eq(entry, interface))
        {
            return Err(Error::NoDevice);
        }
        interface.admit()
    }

    /// Removal owns admission already. Descendants retire first so their
    /// references to ancestor services can drain before this check.
    pub(super) fn interfaces_idle(&self) -> Result<()> {
        if self
            .inner
            .lock()
            .interfaces
            .iter()
            .any(|entry| entry.bind_count() != 0)
        {
            Err(Error::Busy)
        } else {
            Ok(())
        }
    }

    /// Refuses driver unbind while a consumer holds one of its services.
    pub(super) fn driver_interfaces_idle(&self, driver: &Arc<Driver>) -> Result<()> {
        if self
            .inner
            .lock()
            .interfaces
            .iter()
            .any(|entry| entry.belongs_to(driver) && entry.bind_count() != 0)
        {
            Err(Error::Busy)
        } else {
            Ok(())
        }
    }

    /// Withdraws one service by identity while holding the device lock.
    pub(super) fn detach_interface(&self, interface: &Arc<Interface>) {
        self.inner
            .lock()
            .interfaces
            .retain(|entry| !Arc::ptr_eq(entry, interface));
    }

    /// A probe may publish driver-scoped services, but consumers only see
    /// them after the successful binding publishes BOUND.
    fn interface_ready(&self, interface: &Interface) -> bool {
        let state = self.state();
        if interface.is_driver_scoped() {
            state == state::BOUND
        } else {
            !matches!(state, state::REMOVING | state::DEAD)
        }
    }

    /// Finds the highest compatible version of an interface currently visible to consumers.
    pub(super) fn find_interface(&self, name: &str, min_version: u32) -> Option<Arc<Interface>> {
        self.inner
            .lock()
            .interfaces
            .iter()
            .filter(|entry| {
                entry.name() == name
                    && entry.is_live()
                    && entry.version() >= min_version
                    && self.interface_ready(entry)
            })
            .max_by_key(|entry| entry.version())
            .cloned()
    }

    /// Returns every interface this device publishes.
    pub fn interfaces(&self) -> Vec<Arc<Interface>> {
        self.inner.lock().interfaces.clone()
    }
}

/// Collects the description of a device before it is published.
pub struct DeviceBuilder {
    /// Validated name used to assemble the final device path.
    name: Box<str>,
    /// Parent to attach at publication, defaulting to the framework root.
    parent: Option<Arc<Device>>,
    /// Bus chosen by the enumerator before publication.
    bus: Option<Arc<Bus>>,
    /// Publishing module, or none for a kernel-owned device.
    owner: Option<Arc<Module>>,
    /// Optional firmware identity attached to the completed node.
    fwnode: Option<FirmwareNode>,
    /// Mutable properties frozen into a sorted collection on publication.
    properties: PropertyBuilder,
    /// Physical resource windows collected before publication.
    resources: Vec<Resource>,
    /// Interrupt descriptions collected before domain mapping.
    irqs: Vec<DeviceIrq>,
    /// DMA address mask to publish with the device.
    dma_mask: u64,
}

impl DeviceBuilder {
    /// Starts describing a device named `name`.
    pub fn new(owner: Option<&Arc<Module>>, name: &str) -> Result<Self> {
        if name.is_empty() || name.len() > MAX_NAME || name.contains('/') {
            return Err(Error::InvalidArgument);
        }
        Ok(Self {
            name: String::from(name).into_boxed_str(),
            parent: None,
            bus: None,
            owner: owner.cloned(),
            fwnode: None,
            properties: PropertyBuilder::new(),
            resources: Vec::new(),
            irqs: Vec::new(),
            dma_mask: u64::MAX,
        })
    }

    /// Sets the parent device.
    pub fn set_parent(&mut self, parent: Arc<Device>) {
        self.parent = Some(parent);
    }

    /// Sets the bus the device is attached to.
    pub fn set_bus(&mut self, bus: Arc<Bus>) {
        self.bus = Some(bus);
    }

    /// Attaches a firmware description node.
    pub fn set_fwnode(&mut self, kind: u32, token: u64) -> Result<()> {
        // ABI kinds are device tree, ACPI, and synthetic.
        if !(1..=3).contains(&kind) {
            return Err(Error::InvalidArgument);
        }
        self.fwnode = Some(FirmwareNode { kind, token });
        Ok(())
    }

    /// Restricts the addressing limit reachable with DMA.
    pub fn set_dma_mask(&mut self, mask: u64) {
        self.dma_mask = mask;
    }

    /// Adds or replaces a property.
    pub fn property(&mut self, name: &str, value: PropValue) -> Result<()> {
        self.properties.set(name, value)
    }

    /// Appends a hardware resource.
    pub fn add_resource(&mut self, resource: Resource) -> Result<()> {
        if self.resources.len() >= resource::MAX_RESOURCES {
            return Err(Error::NoSpace);
        }
        self.resources.push(resource);
        Ok(())
    }

    /// Appends a firmware-described interrupt specifier.
    pub fn irq(&mut self, domain: Option<Arc<IrqDomain>>, cells: &[u32]) -> Result<usize> {
        if self.irqs.len() >= resource::MAX_RESOURCES {
            return Err(Error::NoSpace);
        }
        let index = self.irqs.len();
        self.irqs.push(DeviceIrq {
            explicit_domain: domain.is_some(),
            firmware_parent: None,
            domain: Mutex::new(domain),
            cells: cells.to_vec().into_boxed_slice(),
            virq: AtomicU32::new(0),
        });
        Ok(index)
    }
    /// Adds a specifier whose controller may register after firmware publication.
    pub fn firmware_irq(&mut self, phandle: u32, cells: &[u32]) -> Result<usize> {
        if phandle == 0 || phandle == u32::MAX {
            return Err(Error::InvalidArgument);
        }
        let index = self.irq(None, cells)?;
        self.irqs[index].firmware_parent = Some(phandle);
        Ok(index)
    }
}

/// Owns the root of the native device tree.
struct Registry {
    /// Synthetic root that retains all published top-level devices.
    root: Arc<Device>,
}

/// Global tree initialized before buses enumerate their devices.
static REGISTRY: Once<Registry> = Once::new();

/// Creates the permanent kernel-owned root node.
pub(crate) fn init() {
    REGISTRY.call_once(|| {
        let header = ObjHeader::new();
        let root = Arc::new(Device {
            header,
            name: Name::new("devices"),
            path: Box::from("/"),
            parent: None,
            bus: None,
            bus_attachment: Mutex::new(None),
            owner: None,
            fwnode: None,
            properties: Properties::empty(),
            resources: Box::new([]),
            irqs: Box::new([]),
            dma_mask: u64::MAX,
            drvdata: AtomicUsize::new(0),
            state: AtomicU32::new(state::UNBOUND),
            inner: Mutex::new(DeviceInner {
                children: Vec::new(),
                driver: None,
                interfaces: Vec::new(),
            }),
        });
        Registry { root }
    });
}

/// Returns the initialized tree or reports that early boot has yet to create it.
fn registry() -> Result<&'static Registry> {
    REGISTRY.get().ok_or(Error::NotInitialized)
}

/// Returns the root of the device tree.
pub fn root() -> Result<Arc<Device>> {
    Ok(registry()?.root.clone())
}

/// Publishes a described device and attempts to bind a driver to it.
pub fn add(builder: DeviceBuilder) -> Result<Arc<Device>> {
    // Join owner admission before publishing anything. Unload closes new pins
    // and checks active users before sweeping the owner's devices.
    let _owner = module::pin_owner(builder.owner.as_ref(), false)?;
    let bus_attachment = builder
        .bus
        .as_ref()
        .map(|bus| bus.attach(builder.owner.as_ref()))
        .transpose()?;
    let registry = registry()?;
    let parent = match builder.parent {
        Some(parent) => parent,
        None => registry.root.clone(),
    };
    if matches!(parent.state(), state::REMOVING | state::DEAD) {
        return Err(Error::NoDevice);
    }

    let path = if &*parent.path == "/" {
        format!("/{}", builder.name)
    } else {
        format!("{}/{}", parent.path, builder.name)
    };
    {
        let children = parent.inner.lock();
        if children
            .children
            .iter()
            .any(|child| child.name.as_str() == &*builder.name)
        {
            return Err(Error::AlreadyExists);
        }
    }

    let header = ObjHeader::new();
    let device = Arc::new(Device {
        header,
        name: Name::new(&builder.name),
        path: path.into_boxed_str(),
        parent: Some(Arc::downgrade(&parent)),
        bus: builder.bus,
        bus_attachment: Mutex::new(bus_attachment),
        owner: builder.owner,
        fwnode: builder.fwnode,
        properties: builder.properties.build(),
        resources: builder.resources.into_boxed_slice(),
        irqs: builder.irqs.into_boxed_slice(),
        dma_mask: builder.dma_mask,
        drvdata: AtomicUsize::new(0),
        state: AtomicU32::new(state::UNBOUND),
        inner: Mutex::new(DeviceInner {
            children: Vec::new(),
            driver: None,
            interfaces: Vec::new(),
        }),
    });
    let usb = device.usb_interface();
    {
        let mut children = parent.inner.lock();
        // Re-check under the same critical section that publishes the child:
        // the earlier duplicate check raced with any concurrent sibling add.
        if children
            .children
            .iter()
            .any(|child| child.name.as_str() == &*builder.name)
        {
            device.header.poison();
            return Err(Error::AlreadyExists);
        }
        if matches!(parent.state(), state::REMOVING | state::DEAD) {
            device.header.poison();
            return Err(Error::NoDevice);
        }
        // Establish the provider dependency before other probes can discover
        // this child. The attachment also prevents bus unregister during add.
        module::link(device.owner(), device.bus().and_then(|bus| bus.owner()))?;
        children.children.push(device.clone());
        if usb.is_some() {
            USB_GENERATION.fetch_add(1, Ordering::Release);
        }
    }

    if let Some(interface) = usb {
        crate::fs::sysfs::emit_usb("add", interface, None);
    }
    super::probe::attach(&device);
    Ok(device)
}

/// Exclusive ownership of a device's removal transition. Dropping an unfinished
/// claim restores admission. Removal callbacks require the claim.
pub(super) struct Removal {
    /// Claimed node kept alive throughout removal callbacks.
    device: Arc<Device>,
    /// Published state restored when an unfinished claim is dropped.
    previous: u32,
    /// Records whether the owner has committed a replacement state.
    finished: bool,
}

impl Removal {
    /// Closes admission under the device lock, rejecting concurrent probe or removal.
    pub(super) fn claim(device: &Arc<Device>) -> Result<Option<Self>> {
        // Serialize with child publication, which checks the parent's state
        // under this same lock before adding its child.
        let _inner = device.inner.lock();
        loop {
            let previous = device.state();
            match previous {
                state::DEAD => return Ok(None),
                state::PROBING | state::REMOVING => return Err(Error::Busy),
                _ => {}
            }
            if device.transition(previous, state::REMOVING) {
                return Ok(Some(Self {
                    device: device.clone(),
                    previous,
                    finished: false,
                }));
            }
        }
    }

    /// Borrows the device while this claim owns the removal transition.
    pub(super) fn device(&self) -> &Arc<Device> {
        &self.device
    }

    /// Commits the final state and disables automatic rollback.
    pub(super) fn finish(mut self, state: u32) {
        self.device.set_state(state);
        self.finished = true;
    }
}

impl Drop for Removal {
    /// Restores the previous state if removal exited before committing.
    fn drop(&mut self) {
        if !self.finished {
            self.device.set_state(self.previous);
        }
    }
}

/// Removes a device and everything below it. Claim the complete subtree before
/// invoking any callback, so a probing/busy child cannot strand a removed parent.
/// Checked callback failures restore the failing device and unprocessed ancestors
/// to their previous states. Descendant removal is permanent. Its
/// successful teardown is never undone or falsely presented as still bound.
pub fn remove(device: &Arc<Device>) -> Result<()> {
    if Arc::ptr_eq(device, &registry()?.root) {
        return Err(Error::PermissionDenied);
    }

    let mut pending = alloc::vec![device.clone()];
    let mut claims = Vec::new();

    while let Some(device) = pending.pop() {
        if let Some(claim) = Removal::claim(&device)? {
            pending.extend(device.children());
            claims.push(claim);
        }
    }

    for claim in claims.into_iter().rev() {
        let device = claim.device();
        device.interfaces_idle()?;
        super::probe::detach(&claim)?;

        for interface in device.interfaces() {
            match super::iface::withdraw(&interface) {
                Ok(()) | Err(Error::NotFound) => {}
                Err(error) => return Err(error),
            }
        }

        super::irq::release_device_interrupts(device);
        module::unlink(device.owner(), device.bus().and_then(|bus| bus.owner()));
        let usb = device.usb_interface();
        if let Some(parent) = device.parent() {
            let mut children = parent.inner.lock();
            children
                .children
                .retain(|child| !Arc::ptr_eq(child, device));
            if usb.is_some() {
                USB_GENERATION.fetch_add(1, Ordering::Release);
            }
        }
        if let Some(interface) = usb {
            crate::fs::sysfs::emit_usb("remove", interface, None);
        }

        device.header.poison();
        let attachment = device.bus_attachment.lock().take();
        drop(attachment);
        claim.finish(state::DEAD);
    }
    Ok(())
}

/// Applies `visit` to every device in the tree, parents before children.
pub fn for_each<F: FnMut(&Arc<Device>)>(mut visit: F) {
    let Ok(registry) = registry() else {
        return;
    };
    let mut stack = alloc::vec![registry.root.clone()];
    while let Some(device) = stack.pop() {
        visit(&device);
        stack.extend(device.children());
    }
}

/// Returns every device in the tree.
pub fn all() -> Vec<Arc<Device>> {
    let mut devices = Vec::new();
    for_each(|device| devices.push(device.clone()));
    devices
}

/// Withdraws every device owned by a module while its callback contexts remain
/// valid. A refusal leaves the failed device and unprocessed receipts published.
pub(super) fn remove_module_devices(module: &Arc<Module>) -> Result<()> {
    let mut owned = Vec::new();
    for_each(|device| {
        if device
            .owner
            .as_ref()
            .is_some_and(|owner| Arc::ptr_eq(owner, module))
        {
            owned.push(device.clone());
        }
    });
    // Children retire before their parents. The removal call claims complete
    // subtrees, including children owned by kernel clients or other modules.
    owned.sort_unstable_by_key(|device| {
        core::cmp::Reverse(device.path.bytes().filter(|byte| *byte == b'/').count())
    });
    for device in owned {
        remove(&device)?;
    }
    Ok(())
}
