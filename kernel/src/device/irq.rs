//! Interrupt routing and delivery.
//!
//! Interrupts are described by two layers. A *domain* is a controller's view of
//! its own hardware interrupt numbers, and a *virtual interrupt* is an opaque
//! system-wide identity the framework hands to drivers. Domains are registered by
//! ordinary driver modules, so an I/O APIC, a PLIC, or a PCI message-signalled
//! block is added without changing the framework.
//!
//! Delivery retains a descriptor through a short IRQ-safe identity lookup and
//! releases the table lock before invoking callbacks. Unmapping withdraws the
//! identity and drains readers before destroying routing or storage. Retired
//! identities are never reused, and storage grows with live mappings rather
//! than the total number of mappings performed since boot.
//!
//! A handler that must do lengthy work returns [`outcome::WAKE_THREAD`] and the
//! rest runs on a dedicated thread, which is what a storage or host-controller
//! driver needs in order to complete requests without blocking delivery. On a
//! level-triggered line the top half must also mask (or otherwise quiet) the
//! device before returning: until the thread services it, each re-delivery
//! re-runs every handler and re-raises the wake.

use alloc::{
    boxed::Box,
    string::String,
    sync::{Arc, Weak},
    vec::Vec,
};
use core::{
    ffi::c_void,
    sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering},
};

use log::error;

use crate::sys::{
    service::Service,
    smp::IrqSpinLock,
    sync::{Mutex, Once},
};

use super::{
    error::{self, Error, Result},
    handle::HandleTable,
    module::{self, Module},
    obj::{ObjHeader, framework_object},
    tree::Device,
};

/// Marks a hardware mapping whose readers and controller route are retiring.
const RETIRING: u32 = u32::MAX;

/// High bit of the active-call count that blocks new controller callbacks.
const CALLBACKS_CLOSED: u64 = 1 << 63;

/// Largest hardware interrupt space one domain may declare.
pub const MAX_HWIRQ: u32 = 4096;

/// First architecture vector the framework may allocate on x86.
const FIRST_VECTOR: usize = 0x30;
/// One past the last allocatable architecture vector on x86.
const LAST_VECTOR: usize = 0xE0;
/// Number of architecture vectors tracked for dispatch.
const VECTOR_COUNT: usize = 256;

/// Values a handler may return.
pub mod outcome {
    /// The handler serviced the interrupt and needs its thread to run.
    pub const WAKE_THREAD: u32 = 1 << 1;
    /// The handler made a thread runnable and asks for a reschedule.
    pub const RESCHEDULE: u32 = 1 << 2;
}

/// Interrupt trigger and polarity flags.
pub mod trigger {
    /// The line may be shared with other devices.
    pub const SHARED: u32 = 1 << 4;
    /// Leave the line masked after it is requested.
    pub const START_MASKED: u32 = 1 << 5;
}

/// Domain capability flags.
pub mod domain_flags {
    /// The domain is the architecture's root controller and must be consulted
    /// to identify an incoming interrupt.
    pub const ROOT: u32 = 1 << 0;
    /// The domain decodes interrupt specifiers for devices that do not name a
    /// controller of their own.
    ///
    /// Firmware on most platforms describes a device's interrupt as a bare
    /// number relative to the system controller, so one domain has to claim
    /// that role.
    pub const DEFAULT: u32 = 1 << 2;
}

/// Top-half handler.
pub type HandlerFn = unsafe extern "C" fn(context: *mut c_void, virq: u32) -> u32;
/// Threaded bottom-half handler.
pub type ThreadFn = unsafe extern "C" fn(context: *mut c_void, virq: u32);

/// Callbacks an interrupt controller implements.
#[derive(Default)]
pub struct DomainOps {
    /// Decodes firmware specifier cells into a hardware interrupt number.
    pub translate: Option<
        unsafe extern "C" fn(
            context: *mut c_void,
            cells: *const u32,
            count: usize,
            out_hwirq: *mut u64,
            out_flags: *mut u32,
        ) -> i32,
    >,
    /// Programs routing for a newly mapped interrupt.
    pub setup: Option<
        unsafe extern "C" fn(context: *mut c_void, hwirq: u64, virq: u32, flags: u32) -> i32,
    >,
    /// Releases routing for an unmapped interrupt.
    pub teardown: Option<unsafe extern "C" fn(context: *mut c_void, hwirq: u64, virq: u32)>,
    /// Masks a line.
    pub mask: Option<unsafe extern "C" fn(context: *mut c_void, hwirq: u64)>,
    /// Unmasks a line.
    pub unmask: Option<unsafe extern "C" fn(context: *mut c_void, hwirq: u64)>,
    /// Signals end of interrupt.
    pub eoi: Option<unsafe extern "C" fn(context: *mut c_void, hwirq: u64)>,
    /// Redirects a line to another CPU.
    pub set_affinity:
        Option<unsafe extern "C" fn(context: *mut c_void, hwirq: u64, cpu: u32) -> i32>,
    /// Identifies the interrupt currently pending on this CPU.
    pub claim: Option<
        unsafe extern "C" fn(
            context: *mut c_void,
            cpu: u32,
            platform_id: u64,
            out_hwirq: *mut u64,
        ) -> i32,
    >,
    /// Completes an interrupt previously reported by `claim`.
    #[cfg(target_arch = "riscv64")]
    pub complete:
        Option<unsafe extern "C" fn(context: *mut c_void, cpu: u32, platform_id: u64, hwirq: u64)>,
    /// Reports the address and payload a device must write to raise `hwirq`.
    pub compose_message: Option<
        unsafe extern "C" fn(
            context: *mut c_void,
            hwirq: u64,
            out_address: *mut u64,
            out_data: *mut u32,
        ) -> i32,
    >,
    /// Context passed to every callback.
    pub context: *mut c_void,
}

/// An interrupt controller's hardware interrupt space.
#[repr(C)]
pub struct IrqDomain {
    /// ABI identity and lifecycle of this controller registration.
    header: ObjHeader,
    /// Controller name used for lookup identity and diagnostics.
    name: Box<str>,
    /// Firmware controller identifier. Zero means none has been assigned.
    firmware_phandle: AtomicU32,
    /// Module that provides the controller callbacks, if any.
    owner: Option<Arc<Module>>,
    /// Capabilities governing root dispatch and default firmware translation.
    flags: u32,
    /// Immutable hardware operations and their controller context.
    ops: DomainOps,
    /// Number of addressable hardware interrupt slots.
    hwirq_count: u32,
    /// Hardware-to-virtual translations. Zero is unused and `RETIRING` blocks reuse during
    /// teardown.
    map: Box<[AtomicU32]>,
    /// Counts admitted controller calls and records whether admission is closed.
    calls: AtomicU64,
}

framework_object!(IrqDomain);

// SAFETY: domain callbacks and context stay valid until the domain is
// unregistered, which requires every mapping it owns to be gone first.
unsafe impl Send for IrqDomain {}
// SAFETY: the callback table is immutable after registration and the ABI
// requires the callbacks to tolerate concurrent invocation.
unsafe impl Sync for IrqDomain {}

/// Admission guard keeping the controller and its code live through a callback.
struct DomainCall<'a> {
    /// Controller whose active-call count this guard retains.
    domain: &'a IrqDomain,
    /// Keeps the controller's module code executable until the callback returns.
    _owner: module::ModuleGuard,
}

impl Drop for DomainCall<'_> {
    /// Drops the active-call count so a waiting unregister can finish.
    fn drop(&mut self) {
        self.domain.calls.fetch_sub(1, Ordering::Release);
    }
}

impl IrqDomain {
    /// Pins the controller module and atomically admits a callback while the domain is open.
    fn enter_call(&self, allow_unloading: bool) -> Result<DomainCall<'_>> {
        let owner = module::pin_owner(self.owner(), allow_unloading)?;
        self.calls
            .try_update(Ordering::AcqRel, Ordering::Acquire, |calls| {
                if calls < CALLBACKS_CLOSED - 1 {
                    Some(calls + 1)
                } else {
                    None
                }
            })
            .map_err(|_| Error::NoDevice)?;
        Ok(DomainCall {
            domain: self,
            _owner: owner,
        })
    }

    /// Returns the module that registered this domain.
    pub fn owner(&self) -> Option<&Arc<Module>> {
        self.owner.as_ref()
    }

    /// Returns whether this domain is the architecture's root controller.
    pub const fn is_root(&self) -> bool {
        self.flags & domain_flags::ROOT != 0
    }

    /// Resolves a live hardware mapping without acquiring the registration lock.
    fn lookup(&self, hwirq: u64) -> Option<u32> {
        let index = usize::try_from(hwirq).ok()?;
        let slot = self.map.get(index)?;
        match slot.load(Ordering::Acquire) {
            0 | RETIRING => None,
            virq => Some(virq),
        }
    }

    /// Decodes firmware cells through the controller, falling back to the first cell as the
    /// hardware number.
    fn translate(&self, cells: &[u32]) -> Result<(u64, u32)> {
        let _call = self.enter_call(false)?;
        let Some(translate) = self.ops.translate else {
            let hwirq = cells.first().copied().unwrap_or(0);
            return Ok((u64::from(hwirq), 0));
        };
        let mut hwirq = 0u64;
        let mut flags = 0u32;
        // SAFETY: registration validated the callback, and the output pointers
        // address local storage that outlives the call.
        let status = unsafe {
            translate(
                self.ops.context,
                cells.as_ptr(),
                cells.len(),
                &raw mut hwirq,
                &raw mut flags,
            )
        };
        error::from_status(status)?;
        Ok((hwirq, flags))
    }

    /// Programs one line while its descriptor serializes controller updates.
    fn set_masked(&self, hwirq: u64, masked: bool) -> Result<()> {
        let _call = self.enter_call(masked)?;
        let callback = if masked {
            self.ops.mask
        } else {
            self.ops.unmask
        };
        if let Some(callback) = callback {
            // SAFETY: the call guard retains controller context and the ABI
            // requires mask callbacks to be nonblocking controller operations.
            unsafe { callback(self.ops.context, hwirq) };
        }
        Ok(())
    }

    /// Completes delivery through the controller even during teardown if callback admission is
    /// still open.
    fn eoi(&self, hwirq: u64) {
        let Ok(_call) = self.enter_call(true) else {
            return;
        };
        if let Some(eoi) = self.ops.eoi {
            // SAFETY: registration validated the callback.
            unsafe { eoi(self.ops.context, hwirq) };
        }
    }

    /// Returns the message address and payload that raise `hwirq`.
    pub fn compose_message(&self, hwirq: u64) -> Result<(u64, u32)> {
        let _call = self.enter_call(false)?;
        let compose = self.ops.compose_message.ok_or(Error::Unsupported)?;
        let mut address = 0u64;
        let mut data = 0u32;
        // SAFETY: registration validated the callback, and the output pointers
        // address local storage that outlives the call.
        let status = unsafe { compose(self.ops.context, hwirq, &raw mut address, &raw mut data) };
        error::from_status(status)?;
        Ok((address, data))
    }
}

/// One registered handler on a virtual interrupt.
pub struct IrqAction {
    /// Display name used when reporting an action or teardown error.
    name: Box<str>,
    /// Virtual line on which the action was registered.
    virq: u32,
    /// Sharing and initial-mask options attached to this request.
    flags: u32,
    /// Top-half callback invoked from hard-interrupt context.
    handler: HandlerFn,
    /// Optional bottom-half callback executed by the action's worker.
    thread: Option<ThreadFn>,
    /// Opaque pointer passed to both interrupt callbacks.
    context: *mut c_void,
    /// Module that supplies this action's callback code and context.
    owner: Option<Arc<Module>>,
    /// Device whose removal may also remove this action.
    device: Option<Weak<Device>>,
    /// Dedicated service initialized for a threaded action.
    service: Once<Service>,
    /// Coalescing flag for a deferred callback requested by the top half.
    pending: AtomicBool,
    /// Keeps the interrupt provider live until the action has drained.
    provider: Mutex<Option<ActionProvider>>,
}

/// Retention of a separate controller module for the lifetime of an interrupt action.
enum ActionProvider {
    /// Dependency edge from a module-backed action to its controller provider.
    Dependency {
        /// Module that owns the interrupt action.
        consumer: Arc<Module>,
        /// Module that owns the controller serving the action.
        provider: Arc<Module>,
    },
    /// Direct module lease used when the action belongs to the kernel.
    Lease {
        /// Retains the controller code until the action is released.
        _lease: module::ModuleLease,
    },
}

impl ActionProvider {
    /// Links the consumer to a distinct provider or retains a direct lease for a kernel
    /// consumer.
    fn new(consumer: Option<&Arc<Module>>, provider: Option<&Arc<Module>>) -> Result<Option<Self>> {
        let Some(provider) = provider else {
            return Ok(None);
        };

        if let Some(consumer) = consumer {
            if Arc::ptr_eq(consumer, provider) {
                return Ok(None);
            }
            module::link(Some(consumer), Some(provider))?;
            Ok(Some(Self::Dependency {
                consumer: consumer.clone(),
                provider: provider.clone(),
            }))
        } else {
            Ok(Some(Self::Lease {
                _lease: module::lease(provider)?,
            }))
        }
    }
}

impl Drop for ActionProvider {
    /// Unlinks a module consumer. Direct leases release through their own guard.
    fn drop(&mut self) {
        if let Self::Dependency { consumer, provider } = self {
            module::unlink(Some(consumer), Some(provider));
        }
    }
}

// SAFETY: the handler, thread callback, and context outlive the action, which
// is released before its owning module is unloaded.
unsafe impl Send for IrqAction {}
// SAFETY: the callbacks are invoked from interrupt context on any CPU and the
// ABI requires them to tolerate that.
unsafe impl Sync for IrqAction {}

/// Mutable routing and handler state for one virtual interrupt descriptor.
struct DescBinding {
    /// Controller routing this virtual line, if it has been attached.
    domain: Option<Arc<IrqDomain>>,
    /// Hardware interrupt number within the attached controller.
    hwirq: u64,
    /// Controller flags recorded when the virtual line was mapped.
    flags: u32,
    /// Current mask state serialized with controller writes and action changes.
    masked: bool,
    /// Rejects line updates once routing teardown has begun.
    retiring: bool,
    /// Immutable handler list. Edits publish a whole new slice, so dispatch can
    /// take a counted reference to it and release the lock before running any
    /// driver code.
    actions: Arc<[Arc<IrqAction>]>,
    /// Count of device firmware resolutions retaining this mapping.
    device_users: usize,
}

impl DescBinding {
    /// Orders hardware mask writes with software state and handler-list edits.
    /// Controller mask callbacks are IRQ-safe and cannot reenter line control.
    fn set_masked(&mut self, masked: bool) -> Result<()> {
        if self.retiring {
            return Err(Error::NoDevice);
        }
        if self.masked != masked {
            let domain = self.domain.as_ref().ok_or(Error::NoDevice)?;
            domain.set_masked(self.hwirq, masked)?;
            self.masked = masked;
        }
        Ok(())
    }
}

/// Shared record retaining routing and dispatch state for one virtual interrupt.
struct IrqDesc {
    /// Monotonically allocated identity used for lookup and dispatch.
    virq: u32,
    /// Interrupt-safe lock for routing and the published handler snapshot.
    inner: IrqSpinLock<DescBinding>,
    /// Keeps replaced handler snapshots alive until hard-interrupt readers release them.
    /// A later writer reclaims the allocations in sleepable context.
    retired_lists: Mutex<Vec<Arc<[Arc<IrqAction>]>>>,
    /// Number of dispatches currently executing handlers from this descriptor.
    ///
    /// Detaching a handler waits for this to drain, which is what guarantees no
    /// driver code is still running when a module is unloaded.
    in_flight: AtomicU64,
}

/// Controller, descriptor, and architecture-vector registrations.
struct Registry {
    /// Live virtual interrupt descriptors indexed by their unique identities.
    descs: HandleTable<Arc<IrqDesc>>,
    /// Controller registrations available for firmware lookup and teardown.
    domains: Mutex<Vec<Arc<IrqDomain>>>,
    /// Allocation bitmap for architecture vectors managed by this framework.
    vectors: Mutex<[bool; VECTOR_COUNT]>,
    /// Serialises handler-list edits.
    ///
    /// The list itself is guarded by an interrupt-safe lock so delivery can
    /// read it, but a replacement list has to be built with allocation
    /// allowed, which means outside that lock. This mutex makes the
    /// read-modify-write atomic with respect to other registrations.
    registration: Mutex<()>,
}

/// Lock-free architecture vector table used by the x86 delivery path.
static VECTOR_MAP: [AtomicU32; VECTOR_COUNT] = [const { AtomicU32::new(0) }; VECTOR_COUNT];
/// Root controller consulted by architectures that report a generic external
/// interrupt.
static ROOT_DOMAIN: IrqSpinLock<Option<Arc<IrqDomain>>> = IrqSpinLock::new(None);
/// Controller that decodes specifiers for devices without an explicit domain.
static DEFAULT_DOMAIN: Mutex<Option<Arc<IrqDomain>>> = Mutex::new(None);
/// Next virtual interrupt identity. Retired identities are never reused.
static NEXT_VIRQ: AtomicU32 = AtomicU32::new(1);
/// Interrupt registry initialized before module controllers register.
static REGISTRY: Once<Registry> = Once::new();

impl Drop for IrqDesc {
    /// Checks the final descriptor release runs in a context that can sleep.
    fn drop(&mut self) {
        crate::sys::context::assert_sleepable("irq: descriptor destruction");
    }
}

/// Creates the empty interrupt, domain, and vector registries.
pub(crate) fn init() {
    REGISTRY.call_once(|| Registry {
        descs: HandleTable::new(),
        domains: Mutex::new(Vec::new()),
        vectors: Mutex::new([false; VECTOR_COUNT]),
        registration: Mutex::new(()),
    });
}

/// Returns the initialized interrupt registry.
fn registry() -> Result<&'static Registry> {
    REGISTRY.get().ok_or(Error::NotInitialized)
}

/// Takes a counted reference to a live interrupt descriptor through the IRQ-safe handle table.
fn desc(virq: u32) -> Option<Arc<IrqDesc>> {
    // The table or retiring writer retains a strong reference until every
    // reader has dropped its clone. No reader can free a descriptor in an IRQ.
    registry().ok()?.descs.with(virq as usize, Arc::clone)
}

/// Allocates a fresh virtual identity and publishes an initially masked descriptor.
fn allocate_desc() -> Result<Arc<IrqDesc>> {
    let virq = NEXT_VIRQ
        .try_update(Ordering::Relaxed, Ordering::Relaxed, |next| {
            (next < RETIRING - 1).then_some(next + 1)
        })
        .map_err(|_| Error::NoSpace)?;

    let record = Arc::new(IrqDesc {
        virq,
        inner: IrqSpinLock::new(DescBinding {
            domain: None,
            hwirq: 0,
            flags: 0,
            masked: true,
            retiring: false,
            actions: Arc::from([]),
            device_users: 0,
        }),
        retired_lists: Mutex::new(Vec::new()),
        in_flight: AtomicU64::new(0),
    });
    registry()?.descs.insert(virq as usize, record.clone());
    Ok(record)
}

/// Waits for the readers of an unpublished descriptor before releasing its final reference.
fn drain_desc(record: Arc<IrqDesc>) {
    // Withdrawal removed the only source of new clones. The retiring writer
    // remains the final owner until IRQ and thread readers have all returned.
    while Arc::strong_count(&record) != 1 {
        core::hint::spin_loop();
    }
    drop(record);
}

/// Retains a replaced handler snapshot and reclaims snapshots now owned only by the writer.
fn retire_list(record: &IrqDesc, previous: Arc<[Arc<IrqAction>]>) {
    let mut retired = record.retired_lists.lock();
    retired.push(previous);
    retired.retain(|list| Arc::strong_count(list) != 1);
}

/// Registers an interrupt controller domain.
///
/// # Safety
///
/// Every callback in `ops` must follow the domain ABI and stay executable until
/// the domain is unregistered. Mask, unmask, EOI, claim and complete run in IRQ
/// context and must not block. Callbacks must tolerate concurrent invocation.
/// they must not withdraw their own domain/current mapping, and setup must not
/// recursively register or unregister IRQ mappings or handlers. Mask and unmask
/// are controller operations and must not call back into IRQ line control.
pub unsafe fn register_domain(
    owner: Option<&Arc<Module>>,
    name: &str,
    flags: u32,
    hwirq_count: u32,
    ops: DomainOps,
) -> Result<Arc<IrqDomain>> {
    if name.is_empty() || hwirq_count == 0 || hwirq_count > MAX_HWIRQ {
        return Err(Error::InvalidArgument);
    }
    if flags & domain_flags::ROOT != 0 && ops.claim.is_none() {
        return Err(Error::InvalidArgument);
    }
    let _owner = module::pin_owner(owner, false)?;
    let registry = registry()?;
    let registration = registry.registration.lock();
    let mut domains = registry.domains.lock();
    if domains.iter().any(|domain| &*domain.name == name) {
        return Err(Error::AlreadyExists);
    }

    let mut map = Vec::new();
    map.resize_with(hwirq_count as usize, || AtomicU32::new(0));
    let header = ObjHeader::new();
    let domain = Arc::new(IrqDomain {
        header,
        name: String::from(name).into_boxed_str(),
        firmware_phandle: AtomicU32::new(0),
        owner: owner.cloned(),
        flags,
        ops,
        hwirq_count,
        map: map.into_boxed_slice(),
        calls: AtomicU64::new(0),
    });
    domains.push(domain.clone());
    drop(domains);

    {
        let mut root = ROOT_DOMAIN.lock();
        if domain.is_root() && root.is_none() {
            *root = Some(domain.clone());
            #[cfg(target_arch = "riscv64")]
            crate::arch::set_external_interrupts(true);
        }
    }
    if flags & domain_flags::DEFAULT != 0 {
        let mut default = DEFAULT_DOMAIN.lock();
        if default.is_none() {
            *default = Some(domain.clone());
        }
    }
    drop(registration);
    super::probe::retrigger();
    Ok(domain)
}

/// Unregisters a domain once none of its interrupts are in use. Closes callback
/// admission and drains earlier calls before returning. Call from thread
/// context outside this domain's callbacks.
pub fn unregister_domain(domain: &Arc<IrqDomain>) -> Result<()> {
    unregister_domain_inner(domain, false)
}

/// Removes a controller and permits retirement of its unused virtual mappings.
fn force_unregister_domain(domain: &Arc<IrqDomain>) -> Result<()> {
    unregister_domain_inner(domain, true)
}

/// Closes controller admission, drains callbacks, and withdraws unused routing and registry
/// entries.
fn unregister_domain_inner(domain: &Arc<IrqDomain>, retire_unused: bool) -> Result<()> {
    let _pin = module::pin_owner(domain.owner(), true)?;
    let registration = registry()?.registration.lock();

    match domain.header.state() {
        super::obj::ObjState::Dead => return Ok(()),
        super::obj::ObjState::Removing => return Err(Error::Busy),
        _ => {}
    }

    for index in 0..domain.hwirq_count as usize {
        let virq = domain.map[index].load(Ordering::Acquire);
        if virq == 0 {
            continue;
        }
        if !retire_unused || virq == RETIRING {
            return Err(Error::Busy);
        }
        if let Some(record) = desc(virq)
            && {
                let inner = record.inner.lock();
                !inner.actions.is_empty() || inner.device_users != 0
            }
        {
            return Err(Error::Busy);
        }
    }

    domain.calls.fetch_or(CALLBACKS_CLOSED, Ordering::AcqRel);
    domain.header.set_state(super::obj::ObjState::Removing);
    drop(registration);
    // Callbacks may sleep or reenter other registration operations. Close their
    // admission under the registry interlock, then drain without holding it.
    while domain.calls.load(Ordering::Acquire) != CALLBACKS_CLOSED {
        core::hint::spin_loop();
    }
    for index in 0..domain.hwirq_count as usize {
        let virq = domain.map[index].swap(RETIRING, Ordering::AcqRel);
        if virq != 0 {
            unbind_desc(virq);
            if let Some(mask) = domain.ops.mask {
                // SAFETY: callback admission is closed and drained. This writer
                // retains controller context and executable backing until return.
                unsafe { mask(domain.ops.context, index as u64) };
            }
            if let Some(teardown) = domain.ops.teardown {
                // SAFETY: as above, with no mapping reader or action remaining.
                unsafe { teardown(domain.ops.context, index as u64, virq) };
            }
        }
        domain.map[index].store(0, Ordering::Release);
    }

    // Root dispatch borrows under this lock through claim and complete.
    // Clearing the slot waits for a reader already executing controller code.
    let previous = {
        let mut root = ROOT_DOMAIN.lock();
        if root
            .as_ref()
            .is_some_and(|entry| Arc::ptr_eq(entry, domain))
        {
            #[cfg(target_arch = "riscv64")]
            crate::arch::set_external_interrupts(false);
            root.take()
        } else {
            None
        }
    };
    drop(previous);

    let previous = {
        let mut default = DEFAULT_DOMAIN.lock();
        if default
            .as_ref()
            .is_some_and(|entry| Arc::ptr_eq(entry, domain))
        {
            default.take()
        } else {
            None
        }
    };
    drop(previous);
    if let Ok(registry) = registry() {
        registry
            .domains
            .lock()
            .retain(|entry| !Arc::ptr_eq(entry, domain));
    }
    domain.header.poison();
    Ok(())
}

/// Unpublishes a virtual identity and waits for existing descriptor readers to finish.
fn unbind_desc(virq: u32) {
    if let Ok(registry) = registry()
        && let Some(record) = registry.descs.remove(virq as usize)
    {
        drain_desc(record);
    }
}

/// Maps a hardware interrupt into the virtual interrupt space.
pub fn create_mapping(domain: &Arc<IrqDomain>, hwirq: u64, flags: u32) -> Result<u32> {
    let _call = domain.enter_call(false)?;
    let index = usize::try_from(hwirq).map_err(|_| Error::InvalidArgument)?;
    if index >= domain.hwirq_count as usize {
        return Err(Error::InvalidArgument);
    }
    let _registration = registry()?.registration.lock();
    if domain.header.state() != super::obj::ObjState::Live {
        return Err(Error::NoDevice);
    }
    if let Some(existing) = domain.lookup(hwirq) {
        return Ok(existing);
    }
    if domain.map[index].load(Ordering::Acquire) == RETIRING {
        return Err(Error::Busy);
    }

    let record = allocate_desc()?;
    if domain.map[index]
        .compare_exchange(0, record.virq, Ordering::AcqRel, Ordering::Acquire)
        .is_err()
    {
        let virq = record.virq;
        drop(record);
        unbind_desc(virq);
        return domain.lookup(hwirq).ok_or(Error::Busy);
    }

    {
        let mut inner = record.inner.lock();
        inner.domain = Some(domain.clone());
        inner.hwirq = hwirq;
        inner.flags = flags;
        inner.masked = true;
    }

    if let Some(setup) = domain.ops.setup {
        // SAFETY: registration validated the callback and the mapping is
        // published so the controller may reference it immediately.
        let status = unsafe { setup(domain.ops.context, hwirq, record.virq, flags) };
        if let Err(error) = error::from_status(status) {
            domain.map[index].store(RETIRING, Ordering::Release);
            let retired = registry()?
                .descs
                .remove(record.virq as usize)
                .ok_or(Error::NotFound)?;
            drop(record);
            drop(_registration);
            drain_desc(retired);
            let _registration = registry()?.registration.lock();
            domain.map[index].store(0, Ordering::Release);
            return Err(error);
        }
    }
    Ok(record.virq)
}

/// Removes a hardware interrupt mapping after every handler has been released.
pub fn destroy_mapping(domain: &Arc<IrqDomain>, hwirq: u64) -> Result<()> {
    let _call = domain.enter_call(true)?;
    let index = usize::try_from(hwirq).map_err(|_| Error::InvalidArgument)?;
    if index >= domain.hwirq_count as usize {
        return Err(Error::InvalidArgument);
    }
    let registration = registry()?.registration.lock();
    let virq = domain.map[index].load(Ordering::Acquire);
    if virq == 0 {
        return Err(Error::NotFound);
    }
    if virq == RETIRING {
        return Err(Error::Busy);
    }
    let record = desc(virq).ok_or(Error::NotFound)?;
    {
        let mut inner = record.inner.lock();
        if !inner.actions.is_empty()
            || inner.device_users != 0
            || inner
                .domain
                .as_ref()
                .is_none_or(|mapped| !Arc::ptr_eq(mapped, domain))
            || inner.hwirq != hwirq
        {
            return Err(Error::Busy);
        }
        inner.set_masked(true)?;
        inner.retiring = true;
    }
    domain.map[index].store(RETIRING, Ordering::Release);
    let retired = registry()?
        .descs
        .remove(virq as usize)
        .ok_or(Error::NotFound)?;
    drop(record);
    // Readers may be completing a sleeping control callback or joining a
    // threaded action. Let them acquire the registration mutex while draining.
    // RETIRING prevents reuse of this hardware route until teardown completes.
    drop(registration);
    drain_desc(retired);
    if let Some(teardown) = domain.ops.teardown {
        // SAFETY: all descriptor readers and released threaded actions drained
        // before controller routing or its vector resources can be destroyed.
        unsafe { teardown(domain.ops.context, hwirq, virq) };
    }
    let _registration = registry()?.registration.lock();
    domain.map[index].store(0, Ordering::Release);
    Ok(())
}

/// Associates a registered controller with its firmware identity. Called by
/// the controller's probe after initialization, before consumers can map it.
pub fn set_domain_device(domain: &Arc<IrqDomain>, device: &Arc<Device>) -> Result<()> {
    let phandle = device
        .properties()
        .get("phandle")
        .and_then(|value| value.as_u64())
        .and_then(|value| u32::try_from(value).ok())
        .filter(|value| *value != 0 && *value != u32::MAX)
        .ok_or(Error::InvalidArgument)?;
    let _owner = module::pin_owner(domain.owner(), false)?;
    if let Some(owner) = domain.owner()
        && !device
            .driver()
            .and_then(|driver| driver.owner().cloned())
            .is_some_and(|driver| Arc::ptr_eq(&driver, owner))
    {
        return Err(Error::PermissionDenied);
    }
    let _registration = registry()?.registration.lock();
    if domain.header.state() != super::obj::ObjState::Live
        || matches!(
            device.state(),
            super::tree::state::REMOVING | super::tree::state::DEAD
        )
    {
        return Err(Error::NoDevice);
    }
    let domains = registry()?.domains.lock();
    if domains.iter().any(|other| {
        !Arc::ptr_eq(other, domain) && other.firmware_phandle.load(Ordering::Acquire) == phandle
    }) {
        return Err(Error::AlreadyExists);
    }
    let result = match domain.firmware_phandle.compare_exchange(
        0,
        phandle,
        Ordering::AcqRel,
        Ordering::Acquire,
    ) {
        Ok(_) => Ok(()),
        Err(current) if current == phandle => Ok(()),
        Err(_) => Err(Error::Busy),
    };
    drop(domains);
    drop(_registration);
    if result.is_ok() {
        super::probe::retrigger();
    }
    result
}

/// Finds the live controller that registered a firmware phandle.
fn firmware_domain(phandle: u32) -> Option<Arc<IrqDomain>> {
    registry()
        .ok()?
        .domains
        .lock()
        .iter()
        .find(|domain| {
            domain.header.state() == super::obj::ObjState::Live
                && domain.firmware_phandle.load(Ordering::Acquire) == phandle
        })
        .cloned()
}

/// Resolves the `index`-th firmware interrupt of `device` to a virtual
/// interrupt.
pub fn device_virq(device: &Arc<Device>, index: usize) -> Result<u32> {
    let entry = device.irqs().get(index).ok_or(Error::NotFound)?;
    let mut resolution = entry.resolution();
    if matches!(
        device.state(),
        super::tree::state::REMOVING | super::tree::state::DEAD
    ) {
        return Err(Error::NoDevice);
    }
    if let Some(virq) = entry.virq()
        && desc(virq).is_some()
    {
        return Ok(virq);
    }
    let domain = if let Some(domain) = resolution.clone() {
        domain
    } else if let Some(phandle) = entry.firmware_parent() {
        firmware_domain(phandle).ok_or(Error::Deferred)?
    } else {
        inherited_domain().ok_or(Error::Deferred)?
    };
    let _call = domain.enter_call(false)?;
    let (hwirq, flags) = domain.translate(entry.cells())?;
    let virq = create_mapping(&domain, hwirq, flags)?;
    let _registration = registry()?.registration.lock();
    let record = desc(virq).ok_or(Error::NoDevice)?;
    if domain.header.state() != super::obj::ObjState::Live {
        return Err(Error::NoDevice);
    }
    {
        let mut inner = record.inner.lock();
        inner.device_users = inner.device_users.checked_add(1).ok_or(Error::Busy)?;
    }
    *resolution = Some(domain.clone());
    entry.set_virq(virq);
    Ok(virq)
}

/// Releases firmware routes borrowed for one binding. Shared lines remain
/// mapped while a consumer holds a resolution, including a probe that has
/// resolved the line and still needs to register its action.
pub(crate) fn release_device_mappings(device: &Arc<Device>) {
    for entry in device.irqs() {
        let virq = {
            let mut resolution = entry.resolution();
            let virq = entry.virq();
            entry.set_virq(0);
            if !entry.has_explicit_domain() {
                *resolution = None;
            }
            virq
        };
        let Some(virq) = virq else {
            continue;
        };

        let retire = {
            let Ok(registry) = registry() else {
                continue;
            };
            let _registration = registry.registration.lock();
            let Some(record) = desc(virq) else {
                continue;
            };
            let mut inner = record.inner.lock();
            inner.device_users = inner
                .device_users
                .checked_sub(1)
                .expect("firmware IRQ resolution underflow");
            if inner.device_users == 0 && inner.actions.is_empty() {
                inner.domain.clone().map(|domain| (domain, inner.hwirq))
            } else {
                None
            }
        };
        if let Some((domain, hwirq)) = retire {
            // A new binding may acquire the line before this call. Its user
            // count makes removal return Busy and leaves its route intact.
            if let Err(error) = destroy_mapping(&domain, hwirq)
                && !matches!(error, Error::Busy | Error::NotFound | Error::NoDevice)
            {
                error!("failed to retire firmware virq {virq}: {error:?}");
            }
        }
    }
}

/// Returns the domain that decodes specifiers for a device with no explicit
/// controller.
fn inherited_domain() -> Option<Arc<IrqDomain>> {
    let default = { DEFAULT_DOMAIN.lock().clone() };
    default.or_else(|| ROOT_DOMAIN.lock().clone())
}

/// Attaches a handler to a virtual interrupt.
///
/// # Safety
///
/// `handler` and `thread` must follow the interrupt ABI and stay executable
/// until the action is released.
#[allow(clippy::too_many_arguments)]
pub unsafe fn request(
    owner: Option<&Arc<Module>>,
    device: Option<&Arc<Device>>,
    virq: u32,
    name: &str,
    flags: u32,
    handler: HandlerFn,
    thread: Option<ThreadFn>,
    context: *mut c_void,
) -> Result<Arc<IrqAction>> {
    let _owner = module::pin_owner(owner, false)?;
    let _registration = registry()?.registration.lock();
    let record = desc(virq).ok_or(Error::NotFound)?;
    let domain = record.inner.lock().domain.clone().ok_or(Error::NotFound)?;
    let _provider = module::pin_owner(domain.owner(), false)?;
    if domain.header.state() != super::obj::ObjState::Live {
        return Err(Error::NoDevice);
    }
    let action = Arc::new(IrqAction {
        name: String::from(name).into_boxed_str(),
        virq,
        flags,
        handler,
        thread,
        context,
        owner: owner.cloned(),
        device: device.map(Arc::downgrade),
        service: Once::new(),
        pending: AtomicBool::new(false),
        provider: Mutex::new(ActionProvider::new(owner, domain.owner())?),
    });

    {
        let inner = record.inner.lock();
        if !inner.actions.is_empty()
            && (flags & trigger::SHARED == 0
                || inner
                    .actions
                    .iter()
                    .any(|action| action.flags & trigger::SHARED == 0))
        {
            return Err(Error::Busy);
        }
    }
    if thread.is_some() {
        start_thread(&action)?;
    }

    // Allocate outside the IRQ lock. Registration serializes list edits.
    let snapshot = record.inner.lock().actions.clone();
    let mut replacement = Vec::with_capacity(snapshot.len() + 1);
    replacement.extend(snapshot.iter().cloned());
    replacement.push(action.clone());
    let replacement: Arc<[Arc<IrqAction>]> = Arc::from(replacement);
    let previous = {
        let mut inner = record.inner.lock();
        if flags & trigger::START_MASKED == 0
            && let Err(error) = inner.set_masked(false)
        {
            drop(inner);
            drop(_registration);
            if let Some(service) = action.service.get() {
                service.shutdown();
            }
            return Err(error);
        }
        core::mem::replace(&mut inner.actions, replacement)
    };
    retire_list(&record, previous);
    Ok(action)
}

/// Starts the deferred service that consumes coalesced wake requests for this action.
fn start_thread(action: &Arc<IrqAction>) -> Result<()> {
    let worker = action.clone();
    action.service.call_once(|| {
        Service::interrupt(
            move |_| {
                // Shutdown's final drain must not invent an extra device callback.
                if worker.pending.swap(false, Ordering::AcqRel)
                    && let Some(thread) = worker.thread
                    && let Ok(_pin) = module::pin_owner(worker.owner.as_ref(), true)
                {
                    // SAFETY: release joins service before callback resources or
                    // its owning module may be destroyed.
                    unsafe { thread(worker.context, worker.virq) };
                }
                worker.pending.load(Ordering::Acquire)
            },
            7,
        )
    });
    Ok(())
}

/// Detaches a handler.
///
/// The handler must not be released from its own threaded worker: the final
/// wait observes that thread's exit and would deadlock against itself.
pub fn release(action: &Arc<IrqAction>) -> Result<()> {
    if let Some(service) = action.service.get() {
        service.assert_not_current();
    }
    let record = {
        // Serialize list edits and last-handler masking. The callback drain
        // below runs outside this mutex so unrelated IRQs can still progress.
        let _registration = registry()?.registration.lock();
        let record = desc(action.virq).ok_or(Error::NotFound)?;
        let snapshot = record.inner.lock().actions.clone();
        if snapshot.iter().any(|entry| Arc::ptr_eq(entry, action)) {
            let replacement: Arc<[Arc<IrqAction>]> = snapshot
                .iter()
                .filter(|entry| !Arc::ptr_eq(entry, action))
                .cloned()
                .collect();
            let previous = {
                let mut inner = record.inner.lock();
                if replacement.is_empty() {
                    inner.set_masked(true)?;
                }
                core::mem::replace(&mut inner.actions, replacement)
            };
            retire_list(&record, previous);
        }
        record
    };

    // The handler is no longer reachable from the published list, but a
    // dispatch that started before the swap may still be inside it. Wait for
    // those to finish so the caller may free the context or unload the module.
    while record.in_flight.load(Ordering::Acquire) != 0 {
        core::hint::spin_loop();
    }

    if let Some(service) = action.service.get() {
        service.shutdown();
    }
    // Release the provider dependency only after both hard and threaded
    // callbacks have drained. A retained receipt is no longer an active user.
    let provider = { action.provider.lock().take() };
    drop(provider);
    Ok(())
}

/// Masks a virtual interrupt.
pub fn mask(virq: u32) -> Result<()> {
    desc(virq)
        .ok_or(Error::NotFound)?
        .inner
        .lock()
        .set_masked(true)
}

/// Unmasks a virtual interrupt.
pub fn unmask(virq: u32) -> Result<()> {
    desc(virq)
        .ok_or(Error::NotFound)?
        .inner
        .lock()
        .set_masked(false)
}

/// Redirects a virtual interrupt to `cpu`.
pub fn set_affinity(virq: u32, cpu: u32) -> Result<()> {
    let record = desc(virq).ok_or(Error::NotFound)?;
    let (domain, hwirq) = {
        let inner = record.inner.lock();
        (inner.domain.clone(), inner.hwirq)
    };
    let domain = domain.ok_or(Error::NotFound)?;
    let _call = domain.enter_call(false)?;
    let set_affinity = domain.ops.set_affinity.ok_or(Error::Unsupported)?;
    // SAFETY: registration validated the callback.
    error::from_status(unsafe { set_affinity(domain.ops.context, hwirq, cpu) })
}

/// Reserves an architecture interrupt vector for a controller.
///
/// Only x86 has a vector space. Other architectures report
/// [`Error::Unsupported`].
pub fn allocate_vector(virq: u32) -> Result<u32> {
    if !cfg!(target_arch = "x86_64") {
        return Err(Error::Unsupported);
    }
    if desc(virq).is_none() {
        return Err(Error::NotFound);
    }
    let registry = registry()?;
    let mut vectors = registry.vectors.lock();
    for vector in FIRST_VECTOR..LAST_VECTOR {
        if vectors[vector] {
            continue;
        }
        vectors[vector] = true;
        VECTOR_MAP[vector].store(virq, Ordering::Release);
        return Ok(vector as u32);
    }
    Err(Error::NoSpace)
}

/// Releases a vector previously reserved by [`allocate_vector`].
pub fn free_vector(vector: u32) -> Result<()> {
    let index = vector as usize;
    if !(FIRST_VECTOR..LAST_VECTOR).contains(&index) {
        return Err(Error::InvalidArgument);
    }
    let registry = registry()?;
    VECTOR_MAP[index].store(0, Ordering::Release);
    registry.vectors.lock()[index] = false;
    Ok(())
}

/// Result of one architecture interrupt dispatch.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub struct DispatchOutcome {
    /// The delivery belonged to the interrupt subsystem.
    pub handled: bool,
    /// A handler asked for a reschedule on trap return.
    pub reschedule: bool,
}

/// Dispatches an architecture vector. This is the x86 delivery path.
#[cfg(target_arch = "x86_64")]
pub(crate) fn dispatch_vector(vector: u8) -> DispatchOutcome {
    let virq = VECTOR_MAP[vector as usize].load(Ordering::Acquire);
    if virq == 0 {
        return DispatchOutcome::default();
    }
    run(virq)
}

/// Dispatches a generic external interrupt. This is the RISC-V delivery path.
#[cfg(target_arch = "riscv64")]
pub(crate) fn dispatch_external(cpu: u32, platform_id: u64) -> DispatchOutcome {
    let root = ROOT_DOMAIN.lock();
    let Some(domain) = root.as_ref() else {
        return DispatchOutcome::default();
    };
    let Ok(_call) = domain.enter_call(true) else {
        return DispatchOutcome::default();
    };
    let Some(claim) = domain.ops.claim else {
        return DispatchOutcome::default();
    };

    let mut outcome = DispatchOutcome::default();
    // Do not drain an unlimited stream on the hard-interrupt stack. Drivers
    // must quiet level sources. The limit also bounds a burst of distinct claims.
    for _ in 0..64 {
        let mut hwirq = 0u64;
        // SAFETY: registration validated the callback and the output pointer
        // addresses local storage.
        let status = unsafe { claim(domain.ops.context, cpu, platform_id, &raw mut hwirq) };
        if status <= 0 {
            return outcome;
        }
        outcome.handled = true;
        if let Some(virq) = domain.lookup(hwirq) {
            let result = run(virq);
            outcome.reschedule |= result.reschedule;
        } else {
            // A device can raise a line nobody claimed, and it will keep
            // doing so every time it fires. Reporting each one at warn would
            // bury the console under a single misbehaving device.
            log::trace!("unmapped hardware interrupt {hwirq} on {}", domain.name);
        }
        if let Some(complete) = domain.ops.complete {
            // SAFETY: registration validated the callback and `hwirq` was just
            // reported by the matching claim.
            unsafe { complete(domain.ops.context, cpu, platform_id, hwirq) };
        }
    }
    outcome.reschedule = true;
    outcome
}

/// Runs the current top-half snapshot, acknowledges the line, and wakes requested workers.
fn run(virq: u32) -> DispatchOutcome {
    let Some(record) = desc(virq) else {
        return DispatchOutcome::default();
    };

    let mut result = DispatchOutcome::default();

    // Take a counted reference to the handler list and release the lock before
    // running any driver code. Holding it across a callback would deadlock the
    // moment a handler masked or reconfigured the line it is servicing, which
    // is exactly what a threaded handler is expected to do.
    record.in_flight.fetch_add(1, Ordering::AcqRel);
    let (actions, domain, hwirq) = {
        let inner = record.inner.lock();
        (inner.actions.clone(), inner.domain.clone(), inner.hwirq)
    };

    // The framework owns this line, so the architecture must complete the
    // delivery even when no handler claims it. Reporting it unhandled would
    // leave the controller asserted and take the system down over one confused
    // device.
    result.handled = !actions.is_empty();
    // Published actions can finish device work during rollback. Release
    // removes them from this list and drains both callback contexts.
    for action in actions.iter() {
        let Ok(_pin) = module::pin_owner(action.owner.as_ref(), true) else {
            continue;
        };
        // SAFETY: the action is published in this list, and detaching one waits
        // for the in-flight count to drain before returning, so the callback
        // stays executable for the whole call.
        let status = unsafe { (action.handler)(action.context, virq) };
        if status & outcome::RESCHEDULE != 0 {
            result.reschedule = true;
        }
        if status & outcome::WAKE_THREAD != 0 && action.thread.is_some() {
            // Requests coalesce: two pends raised between the worker's wake
            // and its next wait yield exactly one thread run.
            action.pending.store(true, Ordering::Release);
        }
    }

    if let Some(domain) = domain {
        domain.eoi(hwirq);
    }
    // Wake every requesting action on shared lines, after controller EOI.
    // A request arriving during service is retained by both pending states.
    for action in actions.iter() {
        if action.pending.load(Ordering::Acquire)
            && let Some(service) = action.service.get()
        {
            service.request();
            result.reschedule = true;
        }
    }
    drop(actions);
    record.in_flight.fetch_sub(1, Ordering::Release);
    result
}

/// Removes actions attributed to a device and releases its firmware routes.
pub(crate) fn release_device_interrupts(device: &Arc<Device>) {
    for_each_action(|action| {
        action
            .device
            .as_ref()
            .and_then(Weak::upgrade)
            .is_some_and(|owner| Arc::ptr_eq(&owner, device))
    });
    release_device_mappings(device);
}

/// Removes the unbinding module's actions on a device and releases its firmware resolutions.
pub(crate) fn release_device_module_interrupts(device: &Arc<Device>, module: &Arc<Module>) {
    for_each_action(|action| {
        let device_matches = action
            .device
            .as_ref()
            .and_then(Weak::upgrade)
            .is_some_and(|owner| Arc::ptr_eq(&owner, device));
        let module_matches = action
            .owner
            .as_ref()
            .is_some_and(|owner| Arc::ptr_eq(owner, module));
        device_matches && module_matches
    });
    release_device_mappings(device);
}

/// Rejects module exit while another driver still needs its controller routes.
pub(crate) fn check_module_domain_users(module: &Arc<Module>) -> Result<()> {
    let registry = registry()?;
    let _registration = registry.registration.lock();
    let domains = registry.domains.lock();
    for domain in domains.iter().filter(|domain| {
        domain
            .owner()
            .is_some_and(|owner| Arc::ptr_eq(owner, module))
    }) {
        if domain.calls.load(Ordering::Acquire) & !CALLBACKS_CLOSED != 0 {
            return Err(Error::Busy);
        }
        for slot in &domain.map {
            let virq = slot.load(Ordering::Acquire);
            if virq == RETIRING {
                return Err(Error::Busy);
            }
            if let Some(record) = desc(virq) {
                let inner = record.inner.lock();
                if inner.device_users != 0
                    || inner.actions.iter().any(|action| {
                        action
                            .owner
                            .as_ref()
                            .is_none_or(|owner| !Arc::ptr_eq(owner, module))
                    })
                {
                    return Err(Error::Busy);
                }
            }
        }
    }
    Ok(())
}

/// Releases a module's actions before withdrawing its controller registrations.
pub(crate) fn remove_module_interrupts(module: &Arc<Module>) -> Result<()> {
    for_each_action(|action| {
        action
            .owner
            .as_ref()
            .is_some_and(|owner| Arc::ptr_eq(owner, module))
    });
    let registry = registry()?;
    let owned: Vec<Arc<IrqDomain>> = registry
        .domains
        .lock()
        .iter()
        .filter(|domain| {
            domain
                .owner
                .as_ref()
                .is_some_and(|owner| Arc::ptr_eq(owner, module))
        })
        .cloned()
        .collect();
    for domain in owned {
        force_unregister_domain(&domain)?;
    }
    Ok(())
}

/// Snapshots matching actions under the descriptor lock, then releases them outside it.
fn for_each_action<F: Fn(&Arc<IrqAction>) -> bool>(select: F) {
    let Ok(registry) = registry() else {
        return;
    };
    for id in registry.descs.keys() {
        let virq = id as u32;
        let Some(record) = desc(virq) else {
            continue;
        };
        let matching: Vec<Arc<IrqAction>> = {
            let snapshot = record.inner.lock().actions.clone();
            snapshot.iter().filter(|a| select(a)).cloned().collect()
        };
        drop(record);
        for action in matching {
            if let Err(error) = release(&action) {
                error!(
                    "failed to release {} on virq {virq}: {error:?}",
                    action.name
                );
            }
        }
    }
}
