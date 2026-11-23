//! Module loading, callback lifetimes, and dependencies between drivers.
//!
//! A failed initializer can reclaim its published resources only after all
//! consumers let go. A module that is still in use keeps its image resident.
//! Dependency edges reject cycles and prevent rollback of a used provider.
//!
//! The owning thread closes ordinary admission before detaching devices.
//! Teardown keeps cleanup callbacks available and holds the executable image
//! until all owning references are gone. A partial unload can resume without
//! invoking the module's exit callback twice.

use alloc::{
    collections::{BTreeMap, BTreeSet},
    sync::Arc,
    vec::Vec,
};
use core::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use crate::{
    fs::devfs::{self, OwnerId},
    sys::sync::{Mutex, Once},
};

use super::{
    abi::loader::Image,
    error::{Error, Result},
    name::Name,
    obj::{ObjHeader, framework_object},
};

/// Module lifecycle state.
mod state {
    /// Initialization admits callbacks while excluding userspace unload.
    pub const INITIALIZING: u32 = 0;
    /// The module is initialized and admits callbacks.
    pub const ACTIVE: u32 = 1;
    /// One thread owns removal and is closing callback admission.
    pub const ROLLING_BACK: u32 = 2;
    /// The module has been torn down.
    pub const DEAD: u32 = 3;
    /// A partial removal can resume before invoking the exit callback.
    pub const QUIESCED: u32 = 4;
    /// Cleanup can resume after exit without invoking it a second time.
    pub const EXITED: u32 = 5;
}

/// Maximum byte length accepted by the module registry and the unload syscall.
pub(super) const MAX_NAME_BYTES: usize = 64;

/// Stable numeric identity used for dependency bookkeeping.
#[repr(transparent)]
#[derive(Copy, Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct ModuleId(
    /// Numeric identifier also stored in the module's object header.
    u64,
);

impl ModuleId {
    /// Returns the numeric identity.
    pub const fn get(self) -> u64 {
        self.0
    }
}

/// Callback invoked once when a module is loaded.
pub type InitFn = unsafe extern "C" fn(module: *const core::ffi::c_void) -> i32;
/// Callback invoked once after the module's drivers have detached.
pub type ExitFn = unsafe extern "C" fn(module: *const core::ffi::c_void);

/// Validated identity and entry points supplied by the ELF module.
pub struct Definition {
    /// Module name exposed to drivers and userspace.
    pub name: Name,
    /// Initialization callback inside the loaded image.
    pub init: InitFn,
    /// Optional shutdown callback inside the loaded image.
    pub exit: Option<ExitFn>,
}

/// Counts dependency receipts in both directions so repeated users can release them independently.
struct Edges {
    /// Modules this module depends on, with an edge multiplicity.
    depends_on: BTreeMap<ModuleId, u64>,
    /// Modules that depend on this module, with an edge multiplicity.
    dependents: BTreeMap<ModuleId, u64>,
}

/// A loaded unit of driver code.
#[repr(C)]
pub struct Module {
    /// Stable handle identity and visibility during teardown.
    header: ObjHeader,
    /// Registry name with storage suitable for callers of the C ABI.
    name: Name,
    /// Publication and teardown phase used to admit callbacks and leases.
    state: AtomicU32,
    /// Number of callbacks currently pinning the module.
    active: AtomicU64,
    /// Number of longer-lived users keeping the module resident.
    leases: AtomicU64,
    /// Closes admission to ABI mutex operations during module teardown.
    pub(crate) mutexes_closed: core::sync::atomic::AtomicBool,
    /// Incoming and outgoing dependency counts under the registry graph lock.
    edges: Mutex<Edges>,
    /// Marks modules selected for early boot as permanent.
    boot: bool,
    /// Shutdown callback that the unload owner takes before invoking it.
    exit: Mutex<Option<ExitFn>>,
    /// Executable image retained until the last owning reference is dropped.
    _image: Image,
}

framework_object!(Module);

impl Module {
    /// Returns this module's dependency-graph identity.
    pub const fn id(&self) -> ModuleId {
        ModuleId(self.header.id())
    }

    /// Returns this module's name.
    pub fn name(&self) -> &str {
        self.name.as_str()
    }

    /// Returns this module's name as a NUL-terminated pointer for the ABI.
    pub fn name_c_ptr(&self) -> *const core::ffi::c_char {
        self.name.as_c_ptr()
    }

    /// Returns whether the module may still register objects.
    pub fn is_registering(&self) -> bool {
        state_allows(self.state.load(Ordering::SeqCst), false)
    }

    /// Returns the number of long-lived consumers keeping this module resident.
    pub fn lease_count(&self) -> u64 {
        self.leases.load(Ordering::SeqCst)
    }
}

/// Returns the devfs owner for a module or the kernel.
pub(crate) fn devfs_owner(module: Option<&Arc<Module>>) -> OwnerId {
    module.map_or(OwnerId::KERNEL, |module| OwnerId::new(module.id().get()))
}

/// Keeps a module resident during a callback.
pub struct ModuleGuard {
    /// The pinned module, or no module for a kernel-owned callback.
    module: Option<Arc<Module>>,
}

impl Drop for ModuleGuard {
    /// Ends the active callback before releasing the module reference.
    fn drop(&mut self) {
        if let Some(module) = self.module.take() {
            let previous = module.active.fetch_sub(1, Ordering::Release);
            debug_assert!(previous != 0, "driver: module callback underflow");
        }
    }
}

/// Keeps a provider module resident while a kernel adapter uses it.
///
/// Interfaces already record module dependency edges. A lease is for kernel
/// adapters that retain a module callback table directly, such as a selected
/// clocksource or another singleton provider.
pub struct ModuleLease {
    /// The resident provider held until the lease ends.
    module: Option<Arc<Module>>,
}

impl Drop for ModuleLease {
    /// Ends the provider lease and allows an idle module to retire.
    fn drop(&mut self) {
        if let Some(module) = self.module.take() {
            module.end_lease();
        }
    }
}

impl ModuleLease {
    /// Returns a lease that owns no module, used for kernel providers.
    pub const fn none() -> Self {
        Self { module: None }
    }
}

impl ModuleGuard {
    /// Returns a guard that pins nothing, used for kernel-owned objects.
    pub const fn none() -> Self {
        Self { module: None }
    }
}

/// Pins `module` for the duration of a callback.
///
/// Cleanup paths pass `allow_rollback` so teardown can still run after the
/// module has left the live state.
pub fn pin(module: &Arc<Module>, allow_rollback: bool) -> Result<ModuleGuard> {
    // State and activity are separate atomics. Their admission/withdrawal
    // operations share an SC order so an entrant's recheck and the retiree's
    // counter check cannot both miss the other side.
    if !state_allows(module.state.load(Ordering::SeqCst), allow_rollback) {
        return Err(Error::NoDevice);
    }
    module.active.fetch_add(1, Ordering::SeqCst);
    if !state_allows(module.state.load(Ordering::SeqCst), allow_rollback) {
        let previous = module.active.fetch_sub(1, Ordering::Release);
        debug_assert!(previous != 0, "driver: module callback underflow");
        return Err(Error::NoDevice);
    }
    Ok(ModuleGuard {
        module: Some(module.clone()),
    })
}

/// Pins an optional module owner, succeeding trivially for kernel objects.
pub fn pin_owner(module: Option<&Arc<Module>>, allow_rollback: bool) -> Result<ModuleGuard> {
    match module {
        Some(module) => pin(module, allow_rollback),
        None => Ok(ModuleGuard::none()),
    }
}

impl Module {
    /// Starts a lease whose lifetime is tracked by an existing owner, such as
    /// an open device file. Every successful call must be paired with end_lease.
    pub(super) fn begin_lease(&self) -> Result<()> {
        if !self.is_registering() {
            return Err(Error::NoDevice);
        }
        self.leases.fetch_add(1, Ordering::SeqCst);
        if !self.is_registering() {
            self.end_lease();
            return Err(Error::NoDevice);
        }
        Ok(())
    }

    /// Releases a lease after its last use of the driver's resources.
    pub(super) fn end_lease(&self) {
        let previous = self.leases.fetch_sub(1, Ordering::Release);
        debug_assert!(previous != 0, "driver: module lease underflow");
    }
}

/// Acquires a long-lived lease on `module`.
pub fn lease(module: &Arc<Module>) -> Result<ModuleLease> {
    module.begin_lease()?;
    Ok(ModuleLease {
        module: Some(module.clone()),
    })
}

/// Leases an optional module owner, succeeding trivially for kernel providers.
pub fn lease_owner(module: Option<&Arc<Module>>) -> Result<ModuleLease> {
    match module {
        Some(module) => lease(module),
        None => Ok(ModuleLease::none()),
    }
}

/// Checks admission for normal callbacks or teardown operations in the given state.
fn state_allows(current: u32, allow_rollback: bool) -> bool {
    matches!(current, state::INITIALIZING | state::ACTIVE)
        || (allow_rollback
            && matches!(
                current,
                state::ROLLING_BACK | state::QUIESCED | state::EXITED
            ))
}

/// Holds resident modules and serializes dependency graph mutations.
struct Registry {
    /// Resident modules indexed by their stable identities.
    modules: Mutex<BTreeMap<ModuleId, Arc<Module>>>,
    /// Serializes cycle checks with edge insertion: checking unlocked against
    /// per-module edge locks lets two opposite-direction dependencies race
    /// into a permanent cycle that prevents rollback.
    graph: Mutex<()>,
}

/// Framework module registry initialized before boot module loading.
static REGISTRY: Once<Registry> = Once::new();

/// Initializes storage for module images and their dependency graph.
pub(crate) fn init() {
    REGISTRY.call_once(|| Registry {
        modules: Mutex::new(BTreeMap::new()),
        graph: Mutex::new(()),
    });
}

/// Returns the initialized module registry or reports that boot has yet to create it.
fn registry() -> Result<&'static Registry> {
    REGISTRY.get().ok_or(Error::NotInitialized)
}

/// Loads a module and runs its initialization callback.
///
/// # Safety
///
/// The definition's callbacks must reside in `image` and follow the module ABI.
pub unsafe fn load(definition: Definition, image: Image, boot: bool) -> Result<Arc<Module>> {
    let Definition { name, init, exit } = definition;
    let registry = registry()?;
    if name.as_str().is_empty()
        || name.as_str().len() > MAX_NAME_BYTES
        || name.as_str().chars().any(char::is_control)
    {
        return Err(Error::InvalidArgument);
    }

    let header = ObjHeader::new();
    let module = Arc::new(Module {
        header,
        name,
        state: AtomicU32::new(state::INITIALIZING),
        active: AtomicU64::new(0),
        leases: AtomicU64::new(0),
        mutexes_closed: core::sync::atomic::AtomicBool::new(false),
        edges: Mutex::new(Edges {
            depends_on: BTreeMap::new(),
            dependents: BTreeMap::new(),
        }),
        boot,
        exit: Mutex::new(exit),
        _image: image,
    });
    let id = module.id();
    {
        let mut modules = registry.modules.lock();
        if modules
            .values()
            .any(|entry| entry.name.as_str() == module.name.as_str())
        {
            return Err(Error::AlreadyExists);
        }
        modules.insert(id, module.clone());
    }

    let handle = super::obj::handle(&module);
    // SAFETY: the module contract guarantees `init` follows the ABI and stays
    // executable, and the registered handle stays valid during the call.
    let status = unsafe { init(handle) };
    if status < 0 {
        // A failed initializer never earns an exit callback.
        module.exit.lock().take();
        {
            let _graph = registry.graph.lock();
            module.state.store(state::ROLLING_BACK, Ordering::SeqCst);
        }
        module.header.set_state(super::obj::ObjState::Removing);
        if let Err(error) = teardown(&module) {
            // Failed initialization may already have published a resource
            // acquired by another thread. Keep its code and receipts resident.
            module.header.set_state(super::obj::ObjState::Live);
            module.state.store(state::ACTIVE, Ordering::SeqCst);
            log::warn!(
                "module {}: initialization failed; cleanup is busy: {error:?}",
                module.name.as_str()
            );
            return Err(Error::from_status(status));
        }
        drop_edges(&module);
        module.state.store(state::DEAD, Ordering::SeqCst);
        module.header.poison();
        registry.modules.lock().remove(&id);
        return Err(Error::from_status(status));
    }

    module.state.store(state::ACTIVE, Ordering::SeqCst);
    super::probe::retrigger();
    Ok(module)
}

/// Takes a sorted snapshot of resident module names without holding the table
/// lock while userspace receives the result.
pub(super) fn names() -> Result<Vec<u8>> {
    let mut modules: Vec<_> = registry()?.modules.lock().values().cloned().collect();
    modules.sort_unstable_by(|left, right| left.name().cmp(right.name()));
    let mut names = Vec::new();
    for module in modules {
        names.extend_from_slice(module.name().as_bytes());
        names.push(b'\n');
    }
    Ok(names)
}

/// Removes a module after closing admission and preparing its resources for
/// shutdown. A failed preflight restores the previous admission state.
/// After teardown begins, a retry resumes in the phase recorded by the last
/// attempt.
pub(super) fn unload(module: &Arc<Module>) -> Result<()> {
    if module.boot {
        return Err(Error::PermissionDenied);
    }

    let registry = registry()?;
    let previous = {
        let _graph = registry.graph.lock();
        let previous = module.state.load(Ordering::SeqCst);
        if !matches!(previous, state::ACTIVE | state::QUIESCED | state::EXITED) {
            return Err(Error::Busy);
        }
        module.state.store(state::ROLLING_BACK, Ordering::SeqCst);
        previous
    };

    if let Err(error) = check_idle(module) {
        module.state.store(previous, Ordering::SeqCst);
        return Err(error);
    }

    module.header.set_state(super::obj::ObjState::Removing);

    if previous != state::EXITED {
        if let Err(error) = prepare_unload(module) {
            module.state.store(state::QUIESCED, Ordering::SeqCst);
            return Err(error);
        }

        let exit = module.exit.lock().take();
        if let Some(exit) = exit {
            let handle = super::obj::handle(module);
            // SAFETY: the module still owns the validated exit callback and
            // its handle is available to cleanup operations.
            unsafe { exit(handle) };
        }
    }

    let result = teardown(module).and_then(|()| {
        // Close cleanup admission before deciding whether it is safe to
        // retire the module. Existing readers keep their Arc until they exit.
        module.state.store(state::DEAD, Ordering::SeqCst);
        if module.active.load(Ordering::SeqCst) != 0 || module.lease_count() != 0 {
            return Err(Error::Busy);
        }
        Ok(())
    });

    if let Err(error) = result {
        module.state.store(state::EXITED, Ordering::SeqCst);
        return Err(error);
    }

    drop_edges(module);
    module.header.poison();
    registry.modules.lock().remove(&module.id());
    super::probe::retrigger();
    Ok(())
}

/// Rejects occupied resources before any irreversible shutdown step.
fn check_idle(module: &Arc<Module>) -> Result<()> {
    check_module_users(module)?;
    super::abi::mutexes::check_module(module)?;
    super::block::check_module_idle(module)?;
    devfs::global()?.can_remove_owner(devfs_owner(Some(module)))?;
    Ok(())
}

/// Drains work, then calls checked removal while the module still has its
/// registered resources and has not yet run exit.
fn prepare_unload(module: &Arc<Module>) -> Result<()> {
    super::work::quiesce_module_workers(module);
    super::driver::detach_module_drivers(module)?;
    super::tree::remove_module_devices(module)?;

    // Foreign IRQ mappings must drain before exit can drop controller context.
    super::irq::check_module_domain_users(module)?;
    Ok(())
}

/// Rejects retirement while dependents, leases, or active callbacks remain.
fn check_module_users(module: &Arc<Module>) -> Result<()> {
    if !module.edges.lock().dependents.is_empty()
        || module.lease_count() != 0
        || module.active.load(Ordering::SeqCst) != 0
    {
        return Err(Error::Busy);
    }
    Ok(())
}

/// Releases every framework object owned by `module`.
///
/// Teardown runs in dependency order: bound drivers are detached before the
/// devices they own disappear, and published services are withdrawn last so
/// consumers can still complete their own teardown.
fn teardown(module: &Arc<Module>) -> Result<()> {
    check_module_users(module)?;
    super::abi::mutexes::check_module(module)?;
    // Queue drain may run accepted callbacks. Keep devices, interrupts, and
    // mappings intact until every timer and queue has finished.
    super::work::quiesce_module_workers(module);
    super::driver::remove_module_drivers(module)?;
    // Hardware remove callbacks get the first chance to withdraw their block
    // registrations while callback contexts are still intact. Sweep only
    // registrations a missing or faulty callback left behind.
    super::tree::remove_module_devices(module)?;
    super::block::remove_module_devices(module)?;
    super::console::remove_module_terminals(module)?;
    // Console destruction may still need driver mappings and event receipts.
    super::abi::types::remove_module_receipts(module, |value| {
        value.is::<super::console::Terminal>()
    });
    super::bus::remove_module_buses(module)?;
    super::iface::remove_module_interfaces(module)?;
    super::irq::remove_module_interrupts(module)?;
    super::work::remove_module_workers(module);
    super::dma::remove_module_buffers(module);
    super::mmio::remove_module_mappings(module);
    if let Ok(devfs) = devfs::global() {
        devfs.force_remove_owner(devfs_owner(Some(module)))?;
    }
    super::abi::mutexes::remove_module(module)?;
    super::abi::events::remove_module_events(module);
    super::abi::types::remove_module_receipts(module, |_| true);
    Ok(())
}

/// Removes the module's outgoing dependencies and releases the matching provider counts.
fn drop_edges(module: &Arc<Module>) {
    let Ok(registry) = registry() else {
        return;
    };
    let providers: Vec<ModuleId> = module.edges.lock().depends_on.keys().copied().collect();
    if providers.is_empty() {
        return;
    }
    let modules = registry.modules.lock();
    for provider in providers {
        if let Some(provider) = modules.get(&provider) {
            provider.edges.lock().dependents.remove(&module.id());
        }
    }
    module.edges.lock().depends_on.clear();
}

/// Records that `consumer` now depends on `provider`.
///
/// Returns [`Error::Deadlock`] if the edge would close a cycle.
pub fn add_dependency(consumer: &Arc<Module>, provider: &Arc<Module>) -> Result<()> {
    if Arc::ptr_eq(consumer, provider) {
        return Ok(());
    }
    let registry = registry()?;
    let _graph = registry.graph.lock();
    if !consumer.is_registering() || !provider.is_registering() {
        return Err(Error::NoDevice);
    }
    if creates_cycle(consumer, provider)? {
        return Err(Error::Deadlock);
    }
    *consumer
        .edges
        .lock()
        .depends_on
        .entry(provider.id())
        .or_insert(0) += 1;
    *provider
        .edges
        .lock()
        .dependents
        .entry(consumer.id())
        .or_insert(0) += 1;
    Ok(())
}

/// Drops one dependency edge previously recorded by [`add_dependency`].
pub fn remove_dependency(consumer: &Arc<Module>, provider: &Arc<Module>) {
    if Arc::ptr_eq(consumer, provider) {
        return;
    }
    decrement(&mut consumer.edges.lock().depends_on, provider.id());
    decrement(&mut provider.edges.lock().dependents, consumer.id());
}

/// Records a dependency between optional owners, ignoring kernel-owned ends.
pub fn link(consumer: Option<&Arc<Module>>, provider: Option<&Arc<Module>>) -> Result<()> {
    match (consumer, provider) {
        (Some(consumer), Some(provider)) => add_dependency(consumer, provider),
        _ => Ok(()),
    }
}

/// Drops a dependency recorded by [`link`].
pub fn unlink(consumer: Option<&Arc<Module>>, provider: Option<&Arc<Module>>) {
    if let (Some(consumer), Some(provider)) = (consumer, provider) {
        remove_dependency(consumer, provider);
    }
}

/// Releases one counted dependency and deletes its entry when the final user leaves.
fn decrement(map: &mut BTreeMap<ModuleId, u64>, key: ModuleId) {
    if let Some(count) = map.get_mut(&key) {
        *count = count.saturating_sub(1);
        if *count == 0 {
            map.remove(&key);
        }
    }
}

/// Returns whether depending on `provider` would make `consumer` reachable
/// from itself.
/// Checks whether adding the proposed edge would close a path back to the consumer.
fn creates_cycle(consumer: &Arc<Module>, provider: &Arc<Module>) -> Result<bool> {
    let registry = registry()?;
    let mut seen = BTreeSet::new();
    let mut queue = Vec::new();
    queue.push(provider.id());
    while let Some(current) = queue.pop() {
        if current == consumer.id() {
            return Ok(true);
        }
        if !seen.insert(current) {
            continue;
        }
        let next: Vec<ModuleId> = {
            let modules = registry.modules.lock();
            match modules.get(&current) {
                Some(module) => module.edges.lock().depends_on.keys().copied().collect(),
                None => Vec::new(),
            }
        };
        queue.extend(next);
    }
    Ok(false)
}

/// Returns a loaded module by name.
pub fn find(name: &str) -> Result<Arc<Module>> {
    registry()?
        .modules
        .lock()
        .values()
        .find(|module| module.name.as_str() == name)
        .cloned()
        .ok_or(Error::NotFound)
}
