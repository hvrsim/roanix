//! Volatile device filesystem for driver nodes and userspace links.
//!
//! Drivers publish operations under kernel-managed names. The registry pins
//! visible nodes and protects their name and enumeration indexes. Driver
//! callbacks run outside that mutex with an activity pin. An open also holds a
//! lifetime pin until the matching close callback finishes.
//!
//! Removal closes admission before withdrawing the vnode. Retired records are
//! released after the registry and namespace guards have been dropped.
//! Userspace directories and symlinks share the name indexes with driver
//! entries. Only the owner of a driver entry can withdraw it.

use crate::sys::event::EventSource;
use crate::sys::smp::IrqSpinLock;

use alloc::{
    boxed::Box,
    collections::BTreeMap,
    string::String,
    sync::{Arc, Weak},
    vec::Vec,
};
use core::{
    any::Any,
    sync::atomic::{AtomicU64, Ordering},
};

use crate::{
    mem::{IoSink, IoSource, VmObject},
    sys::sync::{Mutex, Once},
};

use super::{
    error::{Error, Result},
    path,
    vnode::{
        CreateKind, DirEntry, FileSystem, FileTimes, FilesystemId, IoctlContext, NodeId,
        Permissions, PollEvents, SetAttr, StatFs, TerminalState, Vnode, VnodeAttr, VnodeKey,
        VnodeKind, VnodeOps,
    },
};

const DEVFS_NAME: &str = "devtmpfs";
const ROOT_NODE_ID: u64 = 1;
const NODE_REVOKED: u64 = 1 << 63;
const NODE_OPEN_ONE: u64 = 1 << 32;
const NODE_OPEN_MASK: u64 = ((1 << 31) - 1) << 32;
const NODE_ACTIVE_MASK: u64 = u32::MAX as u64;

/// First readdir cursor value that refers to a real directory entry.
const DIRECTORY_CURSOR_BASE: u64 = 2;

/// Opaque token identifying the code that owns a devfs node.
///
/// The kernel token distinguishes permanent directories that may host
/// userspace entries. Other tokens identify records withdrawn on module unload.
#[repr(transparent)]
#[derive(Copy, Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct OwnerId(u64);

impl OwnerId {
    /// Owner used by kernel-created nodes such as the filesystem root.
    pub const KERNEL: Self = Self(0);

    /// Creates an owner token from a caller-defined value.
    pub const fn new(value: u64) -> Self {
        Self(value)
    }

    /// Returns the numeric value.
    pub const fn get(self) -> u64 {
        self.0
    }
}

/// Stable devfs node identifier.
#[repr(transparent)]
#[derive(Copy, Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct DevNodeId(u64);
impl DevNodeId {
    /// Constructs an identifier from its numeric value.
    const fn new(value: u64) -> Self {
        Self(value)
    }

    /// Converts an identifier from the driver ABI.
    pub(crate) const fn from_raw(value: u64) -> Self {
        Self(value)
    }

    /// Returns the numeric identifier.
    pub const fn get(self) -> u64 {
        self.0
    }
}

/// Optional hardware identity appended to the size-prefixed block registration.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct BlockIdentity {
    /// Hardware serial number, padded with spaces or NUL bytes.
    pub serial: [u8; 20],
    /// Hardware model, padded with spaces or NUL bytes.
    pub model: [u8; 40],
    /// Hardware firmware revision, padded with spaces or NUL bytes.
    pub firmware_rev: [u8; 8],
    /// Hardware namespace number. Zero indicates no namespace identifier.
    pub namespace_id: u32,
}

/// Device vnode type created by a driver.
#[derive(Clone)]
pub enum DeviceNodeKind {
    /// Byte-stream character device.
    Character,
    /// Random-access block device.
    Block {
        /// Size in 512-byte sectors, as reported by sysfs.
        sectors: u64,
        /// Hardware identity shared by the disk and its partitions.
        identity: Option<Arc<BlockIdentity>>,
        /// Partition metadata when the node represents part of a disk.
        partition: Option<PartitionInfo>,
    },
}

/// Immutable partition metadata captured before the devfs node is published.
#[derive(Clone)]
pub struct PartitionInfo {
    /// Name of the containing disk.
    pub disk: Arc<str>,
    /// One-based partition number from the partition table.
    pub number: usize,
    /// Offset from the beginning of the disk in 512-byte sectors.
    pub start: u64,
    /// Unique GPT partition GUID in its on-disk byte order, when available.
    pub uuid: Option<[u8; 16]>,
}

impl DeviceNodeKind {
    /// Maps device metadata to a character or block vnode.
    fn vnode_kind(&self) -> VnodeKind {
        match self {
            Self::Character => VnodeKind::CharacterDevice,
            Self::Block { .. } => VnodeKind::BlockDevice,
        }
    }
}

/// Drives a contiguous-buffer read across every page window of `sink`.
///
/// Device ABIs receive bounded kernel buffers. User frames never become
/// Rust slice references. Transfers stop at buffer and user-page boundaries.
/// The first window keeps the caller's blocking flags. Later windows add
/// `O_NONBLOCK` so a partially satisfied multi-page transfer never blocks
/// waiting for data the device does not have.
pub fn read_windows<F>(
    sink: &mut IoSink<'_>,
    offset: u64,
    flags: u32,
    mut transfer: F,
) -> Result<usize>
where
    F: FnMut(u64, &mut [u8], u32) -> Result<usize>,
{
    let total = sink.len();
    let mut done = 0usize;
    let mut buffer = [0u8; 1024];

    while done < total {
        let window_flags = if done == 0 {
            flags
        } else {
            flags | crate::fs::OpenFlags::NONBLOCK.bits()
        };

        let mut window = match sink.window(done, (total - done).min(buffer.len())) {
            Ok(window) => window,
            Err(_) if done != 0 => break,
            Err(_) => return Err(Error::InvalidArgument),
        };

        if window.is_empty() {
            break;
        }

        let capacity = window.len();
        let count = match transfer(
            offset.saturating_add(done as u64),
            &mut buffer[..capacity],
            window_flags,
        ) {
            Ok(count) => count,
            Err(_) if done != 0 => break,
            Err(error) => return Err(error),
        };

        if count > capacity {
            return Err(Error::Io);
        }
        window.copy_from_slice(&buffer[..count]);
        done += count;

        if count < capacity {
            break;
        }
    }

    Ok(done)
}

/// Drives a contiguous-buffer write across every page window of `source`.
///
/// Follows the same window and blocking rules as [`read_windows`].
pub fn write_windows<F>(
    source: &IoSource<'_>,
    offset: u64,
    flags: u32,
    mut transfer: F,
) -> Result<usize>
where
    F: FnMut(u64, &[u8], u32) -> Result<usize>,
{
    let total = source.len();
    let mut done = 0usize;
    let mut buffer = [0u8; 1024];

    while done < total {
        let window_flags = if done == 0 {
            flags
        } else {
            flags | crate::fs::OpenFlags::NONBLOCK.bits()
        };

        let capacity = {
            let window = match source.window(done, (total - done).min(buffer.len())) {
                Ok(window) => window,
                Err(_) if done != 0 => break,
                Err(_) => return Err(Error::InvalidArgument),
            };

            let capacity = window.len();

            if capacity == 0 {
                break;
            }
            window.copy_to_slice(&mut buffer[..capacity]);
            capacity
        };

        let count = match transfer(
            offset.saturating_add(done as u64),
            &buffer[..capacity],
            window_flags,
        ) {
            Ok(count) => count,
            Err(_) if done != 0 => break,
            Err(error) => return Err(error),
        };

        if count > capacity {
            return Err(Error::Io);
        }
        done += count;

        if count < capacity {
            break;
        }
    }

    Ok(done)
}

/// File operations implemented by a driver-owned device node.
pub trait DeviceNodeOps: Send + Sync {
    /// Resolves an mmap token belonging to this open file description.
    fn mapping_object(
        &self,
        _file_context: usize,
        _offset: u64,
        _length: u64,
    ) -> Result<(Arc<VmObject>, u64)> {
        Err(Error::Unsupported)
    }

    /// Returns the initial byte offset for a new open file description.
    fn initial_offset(&self, _file_context: usize, _flags: u32) -> Result<u64> {
        Ok(0)
    }

    /// Opens a new file description.
    fn open(&self, _flags: u32) -> Result<usize> {
        Ok(0)
    }

    /// Closes a file description.
    fn close(&self, _file_context: usize, _flags: u32) {}

    /// Reads bytes at an explicit offset.
    fn read_at(&self, _offset: u64, _sink: &mut IoSink<'_>) -> Result<usize> {
        Err(Error::Unsupported)
    }

    /// Reads bytes while observing the originating open flags.
    fn read_at_with_flags(
        &self,
        _file_context: usize,
        offset: u64,
        sink: &mut IoSink<'_>,
        _flags: u32,
    ) -> Result<usize> {
        self.read_at(offset, sink)
    }

    /// Writes bytes at an explicit offset.
    fn write_at(&self, _offset: u64, _source: &IoSource<'_>) -> Result<usize> {
        Err(Error::Unsupported)
    }

    /// Writes bytes while observing the originating open flags.
    fn write_at_with_flags(
        &self,
        _file_context: usize,
        offset: u64,
        source: &IoSource<'_>,
        _flags: u32,
    ) -> Result<usize> {
        self.write_at(offset, source)
    }

    /// Returns requested events that are immediately ready.
    fn poll(
        &self,
        _file_context: usize,
        _offset: u64,
        _events: PollEvents,
        _flags: u32,
    ) -> Result<PollEvents> {
        Ok(PollEvents::empty())
    }

    /// Appends events that can wake a readiness rescan.
    fn poll_events<'a>(
        &'a self,
        _file_context: usize,
        _events: PollEvents,
        _output: &mut Vec<EventSource<'a>>,
    ) -> bool {
        false
    }

    /// Returns terminal job-control state for TTY devices.
    fn terminal_state(&self) -> Option<TerminalState> {
        None
    }

    /// Returns the current logical size.
    fn size(&self) -> u64 {
        0
    }

    /// Flushes device state.
    fn sync(&self) -> Result<()> {
        Ok(())
    }

    /// Performs a device-specific control operation.
    fn ioctl(
        &self,
        _file_context: usize,
        _context: IoctlContext,
        _request: u64,
        _value: u64,
        _argument: &mut [u8],
    ) -> Result<u64> {
        Err(Error::NotTty)
    }
}

/// A coherent snapshot of a published device node.
#[derive(Clone)]
pub(crate) struct DeviceInfo {
    pub id: u64,
    pub path: String,
    pub kind: DeviceNodeKind,
}

impl DeviceInfo {
    /// Returns the subsystem name used in the device's sysfs metadata.
    pub fn subsystem(&self) -> &'static str {
        let name = self.path.rsplit('/').next().unwrap_or(&self.path);

        if self.path.starts_with("input/") {
            "input"
        } else if self.path.starts_with("dri/") {
            "drm"
        } else if self.is_block() {
            "block"
        } else if name.starts_with("tty") || name == "console" || name == "ptmx" {
            "tty"
        } else {
            "misc"
        }
    }

    /// Builds the device's canonical path relative to the sysfs root.
    pub fn syspath(&self) -> String {
        let name = self.path.rsplit('/').next().unwrap_or(&self.path);

        if let DeviceNodeKind::Block {
            partition: Some(partition),
            ..
        } = &self.kind
        {
            alloc::format!("devices/virtual/block/{}/{name}", partition.disk)
        } else if self.subsystem() == "input" {
            let index = name.strip_prefix("event").unwrap_or(name);
            alloc::format!("devices/virtual/input/input{index}/{name}")
        } else {
            alloc::format!("devices/virtual/{}/{name}", self.subsystem())
        }
    }

    /// Reports whether this record describes a block device.
    pub fn is_block(&self) -> bool {
        matches!(self.kind, DeviceNodeKind::Block { .. })
    }

    /// Reads input metadata through the same driver ABI as evdev clients.
    pub fn input_attribute(&self, attribute: &str) -> Result<Vec<u8>> {
        let (number, length) = match attribute {
            "name" => (6, 256),
            "properties" => (9, 8),
            "capabilities/ev" => (0x20, 8),
            "capabilities/key" => (0x21, 96),
            "capabilities/rel" => (0x22, 8),
            "capabilities/abs" => (0x23, 8),
            "capabilities/msc" => (0x24, 8),
            "capabilities/led" => (0x31, 8),
            "id/bustype" | "id/vendor" | "id/product" | "id/version" => (2, 8),
            _ => return Err(Error::NotFound),
        };

        let vnode = global()?
            .state
            .lock()
            .records
            .get(&DevNodeId::new(self.id))
            .ok_or(Error::NotFound)?
            .vnode
            .clone();
        let flags = (super::OpenFlags::READ | super::OpenFlags::NONBLOCK).bits();
        let file = vnode.open(flags)?;
        let mut bytes = alloc::vec![0u8; length];
        let request = (2u64 << 30) | ((length as u64) << 16) | (u64::from(b'E') << 8) | number;
        let result = vnode.ioctl(
            file,
            IoctlContext {
                process_id: 0,
                process_group: 0,
                session_id: 0,
                is_session_leader: false,
            },
            request,
            0,
            &mut bytes,
        );
        vnode.close(file, flags);
        result?;

        if attribute == "name" {
            bytes.truncate(bytes.iter().position(|b| *b == 0).unwrap_or(bytes.len()));
            bytes.push(b'\n');
            return Ok(bytes);
        }

        if let Some(field) = attribute.strip_prefix("id/") {
            let offset = match field {
                "bustype" => 0,
                "vendor" => 2,
                "product" => 4,
                _ => 6,
            };

            return Ok(alloc::format!(
                "{:04x}\n",
                u16::from_ne_bytes(bytes[offset..offset + 2].try_into().unwrap())
            )
            .into_bytes());
        }

        let mut words: Vec<_> = bytes
            .as_chunks::<8>()
            .0
            .iter()
            .copied()
            .map(u64::from_ne_bytes)
            .collect();
        while words.len() > 1 && words.last() == Some(&0) {
            words.pop();
        }

        let mut text = String::new();

        for word in words.iter().rev() {
            if !text.is_empty() {
                text.push(' ');
            }
            text.push_str(&alloc::format!("{word:x}"));
        }
        text.push('\n');

        Ok(text.into_bytes())
    }

    /// Linux-compatible device numbers for the native device namespace.
    pub fn numbers(&self) -> (u32, u32) {
        if let Some(index) = self
            .path
            .strip_prefix("input/event")
            .and_then(|s| s.parse::<u32>().ok())
        {
            (13, 64 + index)
        } else if let Some(index) = self
            .path
            .strip_prefix("dri/card")
            .and_then(|s| s.parse::<u32>().ok())
        {
            (226, index)
        } else {
            (if self.is_block() { 259 } else { 240 }, self.id as u32)
        }
    }
}

/// Mounted device namespace.
pub struct Devfs {
    id: FilesystemId,
    next_node: AtomicU64,
    used_nodes: AtomicU64,
    generation: AtomicU64,
    state: Mutex<DevfsState>,
    root: Once<Vnode>,
}

/// Authoritative device and directory records guarded by the registry mutex.
struct DevfsState {
    records: BTreeMap<DevNodeId, DevRecord>,
}

/// Owns a published vnode and its directory-entry indexes.
struct DevRecord {
    /// Userspace entries have no driver owner.
    owner: Option<OwnerId>,
    parent: DevNodeId,
    vnode: Vnode,
    /// Name index used by lookup.
    children: BTreeMap<Arc<[u8]>, DevNodeId>,
    /// Identifier index used by readdir. Names are shared with `children`, and
    /// the ordering lets a batch resume from a cursor without scanning the
    /// whole directory.
    ordered: BTreeMap<DevNodeId, Arc<[u8]>>,
}

/// Vnode state shared by pathname users, driver activity, and open descriptions.
struct DevfsNode {
    filesystem: Weak<Devfs>,
    id: DevNodeId,
    kind: VnodeKind,
    permissions: IrqSpinLock<Permissions>,
    links: AtomicU64,
    times: FileTimes,
    lifecycle: AtomicU64,
    data: DevfsData,
}

/// Pins callback activity until an admitted device operation finishes.
struct NodeActivity<'a> {
    lifecycle: &'a AtomicU64,
}

/// Backend state for one directory entry.
enum DevfsData {
    Directory,
    Symlink(Box<[u8]>),
    Device {
        kind: DeviceNodeKind,
        operations: Arc<dyn DeviceNodeOps>,
    },
}

impl DevfsData {
    /// Infers the vnode type from the published data.
    fn kind(&self) -> VnodeKind {
        match self {
            Self::Directory => VnodeKind::Directory,
            Self::Symlink(_) => VnodeKind::Symlink,
            Self::Device { kind, .. } => kind.vnode_kind(),
        }
    }
}

impl Drop for NodeActivity<'_> {
    /// Releases one callback activity pin when the driver operation finishes.
    fn drop(&mut self) {
        let previous = self.lifecycle.fetch_sub(1, Ordering::Release);
        debug_assert!(previous & NODE_ACTIVE_MASK != 0);
    }
}

static DEVFS: Once<Arc<Devfs>> = Once::new();

impl Devfs {
    /// Creates an empty devfs instance.
    pub fn new() -> Result<Arc<Self>> {
        let filesystem = Arc::new(Self {
            id: FilesystemId::allocate(),
            next_node: AtomicU64::new(ROOT_NODE_ID + 1),
            used_nodes: AtomicU64::new(0),
            generation: AtomicU64::new(0),
            state: Mutex::new(DevfsState {
                records: BTreeMap::new(),
            }),
            root: Once::new(),
        });
        let root_id = DevNodeId::new(ROOT_NODE_ID);
        let root = filesystem.make_node(root_id, Permissions::root(0o755), DevfsData::Directory);
        filesystem.state.lock().records.insert(
            root_id,
            DevRecord {
                owner: Some(OwnerId::KERNEL),
                parent: root_id,
                vnode: root.clone(),
                children: BTreeMap::new(),
                ordered: BTreeMap::new(),
            },
        );
        filesystem.used_nodes.store(1, Ordering::Release);
        filesystem.root.call_once(|| root);

        Ok(filesystem)
    }

    /// Returns the publication sequence observed by the sysfs snapshot cache.
    pub(crate) fn generation(&self) -> u64 {
        self.generation.load(Ordering::Acquire)
    }

    /// Snapshots names and identities under the registry lock. No driver calls
    /// are made while holding it.
    pub(crate) fn devices(&self) -> Vec<DeviceInfo> {
        let state = self.state.lock();
        state
            .records
            .iter()
            .filter_map(|(&id, record)| state.record_info(id, record))
            .collect()
    }

    /// Returns the root directory identifier.
    pub const fn root_id(&self) -> DevNodeId {
        DevNodeId::new(ROOT_NODE_ID)
    }

    /// Creates a driver-owned directory.
    pub fn create_dir(
        self: &Arc<Self>,
        owner: OwnerId,
        parent: DevNodeId,
        name: &[u8],
        mode: u16,
    ) -> Result<DevNodeId> {
        self.create_node(owner, parent, name, mode, DevfsData::Directory)
    }

    /// Creates a driver-owned character or block device node.
    pub fn create_device(
        self: &Arc<Self>,
        owner: OwnerId,
        parent: DevNodeId,
        name: &[u8],
        kind: DeviceNodeKind,
        mode: u16,
        operations: Arc<dyn DeviceNodeOps>,
    ) -> Result<DevNodeId> {
        self.create_node(
            owner,
            parent,
            name,
            mode,
            DevfsData::Device { kind, operations },
        )
    }

    /// Removes one empty, unopened node owned by a driver.
    pub fn remove_node(&self, owner: OwnerId, node: DevNodeId) -> Result<()> {
        let namespace_mutation = super::namespace::mutation();

        if node == self.root_id() {
            return Err(Error::PermissionDenied);
        }

        let mut state = self.state.lock();
        let record = state.records.get(&node).ok_or(Error::NotFound)?;

        if record.owner != Some(owner) {
            return Err(Error::PermissionDenied);
        }

        if record.vnode.is_covered() {
            return Err(Error::Busy);
        }

        if !record.children.is_empty() {
            return Err(Error::NotEmpty);
        }

        let info = state.device_info(node);
        node_operations(&record.vnode)?.try_revoke()?;
        let retired = state.remove(node)?;
        self.used_nodes.fetch_sub(1, Ordering::AcqRel);
        self.generation.fetch_add(1, Ordering::AcqRel);
        drop(state);
        drop(namespace_mutation);
        drop(retired);

        if let Some(info) = info {
            super::sysfs::emit("remove", &info);
        }

        Ok(())
    }

    /// Returns the child of `parent` named `name`.
    pub fn lookup_child(&self, parent: DevNodeId, name: &[u8]) -> Result<DevNodeId> {
        self.state
            .lock()
            .records
            .get(&parent)
            .ok_or(Error::NotFound)?
            .children
            .get(name)
            .copied()
            .ok_or(Error::NotFound)
    }

    /// Pins a published vnode by its device registry identifier.
    pub(crate) fn vnode(&self, node: DevNodeId) -> Result<Vnode> {
        self.state
            .lock()
            .records
            .get(&node)
            .map(|record| record.vnode.clone())
            .ok_or(Error::NotFound)
    }

    /// Checks all owned nodes without revoking them or changing the namespace.
    pub(crate) fn can_remove_owner(&self, owner: OwnerId) -> Result<()> {
        let state = self.state.lock();
        validate_no_foreign_children(&state, owner)?;

        for record in state
            .records
            .values()
            .filter(|record| record.owner == Some(owner))
        {
            if record.vnode.is_covered()
                || node_operations(&record.vnode)?
                    .lifecycle
                    .load(Ordering::Acquire)
                    != 0
            {
                return Err(Error::Busy);
            }
        }

        Ok(())
    }

    /// Revokes and withdraws a driver's namespace after its admission is closed.
    pub(crate) fn force_remove_owner(&self, owner: OwnerId) -> Result<()> {
        if owner == OwnerId::KERNEL {
            return Err(Error::PermissionDenied);
        }

        let mut retired = Vec::new();
        let namespace_mutation = super::namespace::mutation();
        let mut state = self.state.lock();
        validate_no_foreign_children(&state, owner)?;
        let owned: Vec<_> = state
            .records
            .iter()
            .rev()
            .filter(|(_, record)| record.owner == Some(owner))
            .map(|(&id, _)| id)
            .collect();
        if owned.iter().any(|id| state.records[id].vnode.is_covered()) {
            return Err(Error::Busy);
        }

        let mut notifications = Vec::new();

        for &id in &owned {
            node_operations(&state.records[&id].vnode)?.force_revoke();
            notifications.extend(state.device_info(id));
        }

        // IDs are assigned after their parent. Remove children first so each
        // parent can be removed through the same empty-directory path.
        for id in owned {
            retired.push(state.remove(id)?);
            self.used_nodes.fetch_sub(1, Ordering::AcqRel);
        }

        self.generation.fetch_add(1, Ordering::AcqRel);

        drop(state);
        drop(namespace_mutation);
        drop(retired);

        for info in notifications.into_iter().rev() {
            super::sysfs::emit("remove", &info);
        }

        Ok(())
    }

    /// Publishes a driver entry and announces devices after releasing the locks.
    fn create_node(
        self: &Arc<Self>,
        owner: OwnerId,
        parent: DevNodeId,
        name: &[u8],
        mode: u16,
        data: DevfsData,
    ) -> Result<DevNodeId> {
        path::validate_leaf_name(name)?;
        let namespace_mutation = super::namespace::mutation();
        let mut state = self.state.lock();

        let parent_vnode = state.directory(parent)?.vnode.clone();
        let mutation = parent_vnode.mutate_name(name);
        let vnode = self.publish(
            &mut state,
            parent,
            name,
            Some(owner),
            Permissions::root(mode),
            data,
        )?;
        let id = node_operations(&vnode)?.id;
        let info = state.device_info(id);
        self.generation.fetch_add(1, Ordering::AcqRel);
        drop(mutation);
        drop(state);
        drop(namespace_mutation);

        if let Some(info) = info {
            super::sysfs::emit("add", &info);
        }

        Ok(id)
    }

    /// Inserts a child while the registry and the VFS name mutation are held.
    fn publish(
        self: &Arc<Self>,
        state: &mut DevfsState,
        parent: DevNodeId,
        name: &[u8],
        owner: Option<OwnerId>,
        permissions: Permissions,
        data: DevfsData,
    ) -> Result<Vnode> {
        let parent_record = state.directory(parent)?;

        if parent_record.children.contains_key(name) {
            return Err(Error::AlreadyExists);
        }

        // Driver entries cannot depend on a removable userspace directory.
        // Userspace entries cannot keep a module's directory from unloading.
        match owner {
            Some(_) if parent_record.owner.is_none() => return Err(Error::PermissionDenied),
            None => parent_record.check_user_children()?,
            Some(_) => {}
        }

        let id = self
            .next_node
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |id| id.checked_add(1))
            .map(DevNodeId::new)
            .map_err(|_| Error::NoSpace)?;
        let vnode = self.make_node(id, permissions, data);
        let parent_record = state.records.get_mut(&parent).ok_or(Error::NotFound)?;
        let parent_node = node_operations(&parent_record.vnode)?;

        if vnode.kind() == VnodeKind::Directory {
            parent_node.links.fetch_add(1, Ordering::AcqRel);
        }
        parent_node.touch_modified();
        let name = Arc::<[u8]>::from(name);
        parent_record.children.insert(name.clone(), id);
        parent_record.ordered.insert(id, name);
        state.records.insert(
            id,
            DevRecord {
                owner,
                parent,
                vnode: vnode.clone(),
                children: BTreeMap::new(),
                ordered: BTreeMap::new(),
            },
        );
        self.used_nodes.fetch_add(1, Ordering::AcqRel);

        Ok(vnode)
    }

    /// Creates unpublished vnode state with its initial ownership and mode.
    fn make_node(
        self: &Arc<Self>,
        id: DevNodeId,
        permissions: Permissions,
        data: DevfsData,
    ) -> Vnode {
        let kind = data.kind();
        let links = if kind == VnodeKind::Directory { 2 } else { 1 };
        Vnode::new(
            VnodeKey {
                filesystem: self.id,
                node: NodeId::new(id.get()),
            },
            kind,
            Box::new(DevfsNode {
                filesystem: Arc::downgrade(self),
                id,
                kind,
                permissions: IrqSpinLock::new(permissions),
                links: AtomicU64::new(links),
                times: FileTimes::new(),
                lifecycle: AtomicU64::new(0),
                data,
            }),
        )
    }
}

impl FileSystem for Devfs {
    /// Returns the filesystem identity used in vnode keys.
    fn id(&self) -> FilesystemId {
        self.id
    }

    /// Returns the filesystem type reported in the mount table.
    fn name(&self) -> &'static str {
        DEVFS_NAME
    }

    /// Pins the root vnode created during filesystem initialization.
    fn root(&self) -> Vnode {
        self.root
            .get()
            .cloned()
            .expect("devfs: root not initialized")
    }

    /// Reports devfs identity and the number of published vnode records.
    fn statfs(&self) -> StatFs {
        StatFs {
            // Native device filesystem identity, retained across the type rename.
            filesystem_type: 0x5244_4556,
            block_size: crate::mem::PAGE_SIZE,
            total_bytes: 0,
            used_bytes: 0,
            total_nodes: u64::MAX,
            used_nodes: self.used_nodes.load(Ordering::Acquire),
        }
    }
}

impl DevfsNode {
    /// Pins the devfs registry for operations on the tree.
    fn filesystem(&self) -> Result<Arc<Devfs>> {
        self.filesystem.upgrade().ok_or(Error::Io)
    }

    /// Returns the device callback table or a directory type error.
    fn device_operations(&self) -> Result<&Arc<dyn DeviceNodeOps>> {
        match &self.data {
            DevfsData::Device { operations, .. } => Ok(operations),
            DevfsData::Directory => Err(Error::IsDirectory),
            DevfsData::Symlink(_) => Err(Error::InvalidArgument),
        }
    }

    /// Records successful access to the node.
    fn touch_accessed(&self) {
        self.times.touch_accessed();
    }

    /// Records a modification to node contents or metadata.
    fn touch_modified(&self) {
        self.times.touch_modified();
    }

    /// Rejects a reference to a node already withdrawn from the registry.
    fn ensure_live(&self) -> Result<()> {
        if self.lifecycle.load(Ordering::Acquire) & NODE_REVOKED != 0 {
            return Err(Error::NotFound);
        }

        Ok(())
    }

    /// Admits a callback unless the node is revoked or the activity count is full.
    fn begin_activity(&self) -> Result<NodeActivity<'_>> {
        loop {
            let state = self.lifecycle.load(Ordering::Acquire);

            if state & NODE_REVOKED != 0 || state & NODE_ACTIVE_MASK == NODE_ACTIVE_MASK {
                return Err(Error::Busy);
            }

            if self
                .lifecycle
                .compare_exchange_weak(state, state + 1, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
            {
                return Ok(NodeActivity {
                    lifecycle: &self.lifecycle,
                });
            }
        }
    }

    /// Pins an accepted open context unless revocation has started.
    fn mark_open(&self) -> Result<()> {
        loop {
            let state = self.lifecycle.load(Ordering::Acquire);

            if state & NODE_REVOKED != 0 || state & NODE_OPEN_MASK == NODE_OPEN_MASK {
                return Err(Error::Busy);
            }

            if self
                .lifecycle
                .compare_exchange_weak(
                    state,
                    state + NODE_OPEN_ONE,
                    Ordering::AcqRel,
                    Ordering::Acquire,
                )
                .is_ok()
            {
                return Ok(());
            }
        }
    }

    /// Releases an open context after its driver close callback finishes.
    fn mark_closed(&self) {
        let previous = self.lifecycle.fetch_sub(NODE_OPEN_ONE, Ordering::Release);
        debug_assert!(previous & NODE_OPEN_MASK != 0);
    }

    /// Withdraws admission only when no callback or open description remains.
    fn try_revoke(&self) -> Result<()> {
        self.lifecycle
            .compare_exchange(0, NODE_REVOKED, Ordering::AcqRel, Ordering::Acquire)
            .map(|_| ())
            .map_err(|_| Error::Busy)
    }

    /// Closes callback admission for driver teardown and leaves existing references valid for cleanup.
    fn force_revoke(&self) {
        self.lifecycle.fetch_or(NODE_REVOKED, Ordering::AcqRel);
    }
}

impl VnodeOps for DevfsNode {
    /// Exposes the private node type for checked downcasts.
    fn as_any(&self) -> &dyn Any {
        self
    }

    /// Obtains the initial device cursor under callback admission.
    fn initial_offset(&self, _vnode: &Vnode, file_context: usize, flags: u32) -> Result<u64> {
        match &self.data {
            DevfsData::Directory | DevfsData::Symlink(_) => {
                self.ensure_live()?;

                Ok(0)
            }
            DevfsData::Device { operations, .. } => {
                let _activity = self.begin_activity()?;
                operations.initial_offset(file_context, flags)
            }
        }
    }

    /// Opens the driver context and rolls it back if revocation wins before publication.
    fn open(&self, _vnode: &Vnode, flags: u32) -> Result<usize> {
        if !matches!(&self.data, DevfsData::Device { .. }) {
            self.mark_open()?;
            return Ok(0);
        }

        let _activity = self.begin_activity()?;
        let operations = self.device_operations()?;
        let file_context = operations.open(flags)?;

        if let Err(error) = self.mark_open() {
            operations.close(file_context, flags);
            return Err(error);
        }

        Ok(file_context)
    }

    /// Runs the required close callback even after revocation, then releases the open pin.
    fn close(&self, _vnode: &Vnode, file_context: usize, flags: u32) {
        if !matches!(&self.data, DevfsData::Device { .. }) {
            self.mark_closed();
            return;
        }

        // The existing open pin covers the close callback. A revoked node
        // still owes that callback to release the driver's open context.
        if let Ok(operations) = self.device_operations() {
            operations.close(file_context, flags);
        }

        self.mark_closed();
    }

    /// Creates a userspace directory or symbolic link under VFS permissions.
    fn create(
        &self,
        _directory: &Vnode,
        name: &[u8],
        kind: CreateKind,
        permissions: Permissions,
    ) -> Result<Vnode> {
        path::validate_leaf_name(name)?;
        let data = match kind {
            CreateKind::Directory => DevfsData::Directory,
            CreateKind::Symlink(target) => {
                path::validate_symlink_target(&target)?;
                DevfsData::Symlink(target.into_boxed_slice())
            }
            _ => return Err(Error::PermissionDenied),
        };
        let filesystem = self.filesystem()?;
        let mut state = filesystem.state.lock();
        filesystem.publish(&mut state, self.id, name, None, permissions, data)
    }

    /// Rejects hard links, which could expose driver entries under new names.
    fn link(&self, _directory: &Vnode, _name: &[u8], _target: &Vnode) -> Result<()> {
        Err(Error::PermissionDenied)
    }

    /// Removes a userspace entry without withdrawing any driver callbacks.
    fn unlink(&self, _directory: &Vnode, name: &[u8], remove_directory: bool) -> Result<()> {
        let filesystem = self.filesystem()?;
        let mut state = filesystem.state.lock();
        let id = state.child(self.id, name)?;
        let target = &state.records[&id];
        target.check_user_entry()?;
        let is_directory = target.vnode.kind() == VnodeKind::Directory;

        match (remove_directory, is_directory) {
            (true, false) => return Err(Error::NotDirectory),
            (false, true) => return Err(Error::IsDirectory),
            _ => {}
        }

        if !target.children.is_empty() {
            return Err(Error::NotEmpty);
        }

        let retired = state.remove(id)?;
        filesystem.used_nodes.fetch_sub(1, Ordering::AcqRel);
        drop(state);
        drop(retired);

        Ok(())
    }

    /// Moves a userspace entry and optionally replaces a userspace destination.
    fn rename(
        &self,
        source_directory: &Vnode,
        source_name: &[u8],
        target_directory: &Vnode,
        target_name: &[u8],
    ) -> Result<()> {
        path::validate_leaf_name(source_name)?;
        path::validate_leaf_name(target_name)?;
        if source_directory.key().filesystem != target_directory.key().filesystem {
            return Err(Error::CrossDevice);
        }

        let filesystem = self.filesystem()?;
        let destination = node_operations(target_directory)?;
        let mut state = filesystem.state.lock();
        let id = state.child(self.id, source_name)?;
        let source = &state.records[&id];
        source.check_user_entry()?;
        let source_vnode = source.vnode.clone();
        let source_node = node_operations(&source_vnode)?;
        let directory = source_vnode.kind() == VnodeKind::Directory;
        let target_parent = state.directory(destination.id)?;
        target_parent.check_user_children()?;
        let target = target_parent.children.get(target_name).copied();

        if target == Some(id) {
            return Ok(());
        }

        if directory {
            state.check_directory_move(id, destination.id)?;
        }

        let retired = if let Some(target) = target {
            let record = &state.records[&target];
            record.check_user_entry()?;
            let target_is_directory = record.vnode.kind() == VnodeKind::Directory;

            match (directory, target_is_directory) {
                (true, false) => return Err(Error::NotDirectory),
                (false, true) => return Err(Error::IsDirectory),
                _ => {}
            }

            if !record.children.is_empty() {
                return Err(Error::NotEmpty);
            }

            let retired = state.remove(target)?;
            filesystem.used_nodes.fetch_sub(1, Ordering::AcqRel);
            Some(retired)
        } else {
            None
        };

        let parent = state
            .records
            .get_mut(&self.id)
            .expect("devtmpfs rename source parent");
        parent.children.remove(source_name);
        parent.ordered.remove(&id);
        let parent = state
            .records
            .get_mut(&destination.id)
            .expect("devtmpfs rename target parent");
        let name = Arc::<[u8]>::from(target_name);
        parent.children.insert(name.clone(), id);
        parent.ordered.insert(id, name);
        state
            .records
            .get_mut(&id)
            .expect("devtmpfs rename source")
            .parent = destination.id;

        if directory && self.id != destination.id {
            self.links.fetch_sub(1, Ordering::AcqRel);
            destination.links.fetch_add(1, Ordering::AcqRel);
        }
        source_node.times.touch_changed();
        self.touch_modified();
        if self.id != destination.id {
            destination.touch_modified();
        }
        drop(state);
        drop(retired);

        Ok(())
    }

    /// Returns the target of a userspace symbolic link.
    fn readlink(&self, _vnode: &Vnode) -> Result<Box<[u8]>> {
        match &self.data {
            DevfsData::Symlink(target) => {
                self.touch_accessed();
                Ok(target.clone())
            }
            _ => Err(Error::InvalidArgument),
        }
    }

    /// Samples live metadata while holding an activity pin when consulting a device.
    fn getattr(&self, vnode: &Vnode) -> Result<VnodeAttr> {
        self.ensure_live()?;
        let size = match &self.data {
            DevfsData::Directory => 0,
            DevfsData::Symlink(target) => target.len() as u64,
            DevfsData::Device { operations, .. } => {
                let _activity = self.begin_activity()?;
                operations.size()
            }
        };

        let times = self.times.snapshot();
        let permissions = *self.permissions.lock();

        Ok(VnodeAttr {
            key: vnode.key(),
            kind: self.kind,
            size,
            links: self.links.load(Ordering::Acquire),
            mode: permissions.mode,
            uid: permissions.uid,
            gid: permissions.gid,
            accessed_ns: times.accessed_ns,
            modified_ns: times.modified_ns,
            changed_ns: times.changed_ns,
        })
    }

    /// Updates permissions and supported timestamps on a live vnode.
    fn setattr(&self, _vnode: &Vnode, attr: SetAttr) -> Result<()> {
        self.ensure_live()?;

        if attr.size.is_some() {
            return Err(Error::Unsupported);
        }

        self.permissions.lock().update(attr);
        self.times.update(attr);

        Ok(())
    }

    /// Pins the direct child named by the registry's directory index.
    fn lookup(&self, _directory: &Vnode, name: &[u8]) -> Result<Vnode> {
        self.ensure_live()?;

        if self.kind != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }

        let filesystem = self.filesystem()?;
        let state = filesystem.state.lock();
        let record = state.records.get(&self.id).ok_or(Error::NotFound)?;
        let child = record.children.get(name).ok_or(Error::NotFound)?;
        let vnode = state
            .records
            .get(child)
            .map(|record| record.vnode.clone())
            .ok_or(Error::NotFound)?;
        self.touch_accessed();

        Ok(vnode)
    }

    /// Resolves the directory parent through a single registry snapshot.
    fn parent(&self, directory: &Vnode) -> Result<Vnode> {
        self.ensure_live()?;

        if self.kind != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }

        let filesystem = self.filesystem()?;
        let state = filesystem.state.lock();
        let record = state.records.get(&self.id).ok_or(Error::NotFound)?;

        Ok(state
            .records
            .get(&record.parent)
            .map(|parent| parent.vnode.clone())
            .unwrap_or_else(|| directory.clone()))
    }

    /// Reads through the device callback without a userspace open context.
    fn read_at(&self, vnode: &Vnode, offset: u64, sink: &mut IoSink<'_>) -> Result<usize> {
        self.read_at_with_flags(vnode, 0, offset, sink, 0)
    }

    /// Dispatches an open-context read while keeping callback admission pinned.
    fn read_at_with_flags(
        &self,
        _vnode: &Vnode,
        file_context: usize,
        offset: u64,
        sink: &mut IoSink<'_>,
        flags: u32,
    ) -> Result<usize> {
        let _activity = self.begin_activity()?;
        let capacity = sink.len();
        let read =
            self.device_operations()?
                .read_at_with_flags(file_context, offset, sink, flags)?;
        if read > capacity {
            return Err(Error::Io);
        }

        self.touch_accessed();

        Ok(read)
    }

    /// Writes through the device callback without a userspace open context.
    fn write_at(&self, vnode: &Vnode, offset: u64, source: &IoSource<'_>) -> Result<usize> {
        self.write_at_with_flags(vnode, 0, offset, source, 0)
    }

    /// Dispatches an open-context write while keeping callback admission pinned.
    fn write_at_with_flags(
        &self,
        _vnode: &Vnode,
        file_context: usize,
        offset: u64,
        source: &IoSource<'_>,
        flags: u32,
    ) -> Result<usize> {
        let _activity = self.begin_activity()?;
        let capacity = source.len();
        let written =
            self.device_operations()?
                .write_at_with_flags(file_context, offset, source, flags)?;
        if written > capacity {
            return Err(Error::Io);
        }

        self.touch_modified();

        Ok(written)
    }

    /// Queries device readiness while callback admission is pinned.
    fn poll(
        &self,
        _vnode: &Vnode,
        file_context: usize,
        offset: u64,
        events: PollEvents,
        flags: u32,
    ) -> Result<PollEvents> {
        match &self.data {
            DevfsData::Directory | DevfsData::Symlink(_) => {
                self.ensure_live()?;
                let flags = crate::fs::OpenFlags::from_bits_retain(flags);

                Ok(if flags.contains(crate::fs::OpenFlags::READ) {
                    events & (PollEvents::IN | PollEvents::RDNORM)
                } else {
                    PollEvents::empty()
                })
            }
            DevfsData::Device { operations, .. } => {
                let _activity = self.begin_activity()?;
                operations.poll(file_context, offset, events, flags)
            }
        }
    }

    /// Collects wake sources from an admitted device callback.
    fn poll_events<'a>(
        &'a self,
        _vnode: &Vnode,
        file_context: usize,
        events: PollEvents,
        output: &mut Vec<EventSource<'a>>,
    ) -> bool {
        match &self.data {
            DevfsData::Directory | DevfsData::Symlink(_) => false,
            DevfsData::Device { operations, .. } => {
                let Ok(_activity) = self.begin_activity() else {
                    return false;
                };
                operations.poll_events(file_context, events, output)
            }
        }
    }

    /// Returns job-control state while callback admission is pinned.
    fn terminal_state(&self, _vnode: &Vnode) -> Option<TerminalState> {
        match &self.data {
            DevfsData::Directory | DevfsData::Symlink(_) => None,
            DevfsData::Device { operations, .. } => {
                let _activity = self.begin_activity().ok()?;
                operations.terminal_state()
            }
        }
    }

    /// Enumerates live children in device-node identifier order.
    fn readdir(
        &self,
        directory: &Vnode,
        cursor: u64,
        maximum: usize,
    ) -> Result<(Vec<DirEntry>, u64)> {
        self.ensure_live()?;

        if self.kind != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }

        let mut entries = Vec::new();

        if maximum == 0 {
            return Ok((entries, cursor));
        }

        // Cursor values below `DIRECTORY_CURSOR_BASE` are reserved for the two
        // synthetic entries, matching the ordering tmpfs uses.
        let mut next = cursor;

        if next == 0 {
            entries.push(DirEntry {
                name: Arc::<[u8]>::from(&b"."[..]),
                key: directory.key(),
                kind: VnodeKind::Directory,
                offset: 1,
            });
            next = 1;
        }

        if next == 1 && entries.len() < maximum {
            let parent = self.parent(directory)?;
            entries.push(DirEntry {
                name: Arc::<[u8]>::from(&b".."[..]),
                key: parent.key(),
                kind: VnodeKind::Directory,
                offset: DIRECTORY_CURSOR_BASE,
            });
            next = DIRECTORY_CURSOR_BASE;
        }

        if entries.len() == maximum {
            return Ok((entries, next));
        }

        let filesystem = self.filesystem()?;
        let state = filesystem.state.lock();
        let record = state.records.get(&self.id).ok_or(Error::NotFound)?;
        let first = DevNodeId::new(next.max(DIRECTORY_CURSOR_BASE));

        for (id, name) in record.ordered.range(first..) {
            if entries.len() == maximum {
                break;
            }

            let Some(child) = state.records.get(id) else {
                continue;
            };
            next = id.get().saturating_add(1);
            entries.push(DirEntry {
                name: name.clone(),
                key: child.vnode.key(),
                kind: child.vnode.kind(),
                offset: next,
            });
        }

        Ok((entries, next))
    }

    /// Flushes an admitted device or verifies a live directory.
    fn fsync(&self, _vnode: &Vnode) -> Result<()> {
        match &self.data {
            DevfsData::Directory | DevfsData::Symlink(_) => self.ensure_live(),
            DevfsData::Device { operations, .. } => {
                let _activity = self.begin_activity()?;
                operations.sync()
            }
        }
    }

    /// Asks an admitted device to supply backing storage for a mapping.
    fn mapping_object(
        &self,
        _vnode: &Vnode,
        file_context: usize,
        offset: u64,
        length: u64,
    ) -> Result<(Arc<VmObject>, u64)> {
        let _activity = self.begin_activity()?;
        self.device_operations()?
            .mapping_object(file_context, offset, length)
    }

    /// Dispatches a control request through the admitted device operations.
    fn ioctl(
        &self,
        _vnode: &Vnode,
        file_context: usize,
        context: IoctlContext,
        request: u64,
        value: u64,
        argument: &mut [u8],
    ) -> Result<u64> {
        let _activity = self.begin_activity()?;
        self.device_operations()?
            .ioctl(file_context, context, request, value, argument)
    }
}

/// Returns the mounted global devfs instance.
pub fn global() -> Result<&'static Arc<Devfs>> {
    DEVFS.get().ok_or(Error::Io)
}

/// Creates devfs and its shared-memory mountpoint and publishes the initial device namespace.
pub(crate) fn mount_global() -> Result<()> {
    let filesystem = Devfs::new()?;

    // Reserve the shared-memory mountpoint as a kernel-owned directory.
    filesystem.create_dir(OwnerId::KERNEL, filesystem.root_id(), b"shm", 0o1777)?;

    match super::create_dir(b"/dev", 0o755) {
        Ok(_) | Err(Error::AlreadyExists) => {}
        Err(error) => return Err(error),
    }

    let mounted: Arc<dyn FileSystem> = filesystem.clone();
    super::mount(b"/dev", mounted)?;
    DEVFS.call_once(|| filesystem);

    Ok(())
}

// PTY nodes have fixed names. Their metadata is reset for each allocation.
/// Resets a reused PTY's ownership and mode under the namespace mutation gate.
pub(crate) fn reset_pty_permissions(vnode: &Vnode, uid: u32, gid: u32) -> Result<()> {
    let _mutation = super::namespace::topology();
    vnode.setattr(SetAttr {
        mode: Some(0o620),
        uid: Some(uid),
        gid: Some(gid),
        ..Default::default()
    })
}

/// Accesses private devfs state through a generic vnode.
fn node_operations(vnode: &Vnode) -> Result<&DevfsNode> {
    vnode.operations_as::<DevfsNode>().ok_or(Error::CrossDevice)
}

impl DevRecord {
    /// Protects driver entries from userspace unlink, rename, and replacement.
    fn check_user_entry(&self) -> Result<()> {
        if self.owner.is_some() {
            return Err(Error::PermissionDenied);
        }

        Ok(())
    }

    /// Leaves directories owned by unloadable modules free of userspace children.
    fn check_user_children(&self) -> Result<()> {
        if self.owner.is_some_and(|owner| owner != OwnerId::KERNEL) {
            return Err(Error::PermissionDenied);
        }

        Ok(())
    }
}

impl DevfsState {
    /// Resolves a registered directory.
    fn directory(&self, id: DevNodeId) -> Result<&DevRecord> {
        let record = self.records.get(&id).ok_or(Error::NotFound)?;

        if record.vnode.kind() != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }

        Ok(record)
    }

    /// Resolves a direct child while the registry is locked.
    fn child(&self, parent: DevNodeId, name: &[u8]) -> Result<DevNodeId> {
        self.directory(parent)?
            .children
            .get(name)
            .copied()
            .ok_or(Error::NotFound)
    }

    /// Prevents a directory from becoming one of its own ancestors.
    fn check_directory_move(&self, source: DevNodeId, mut parent: DevNodeId) -> Result<()> {
        loop {
            if source == parent {
                return Err(Error::InvalidArgument);
            }

            let next = self.directory(parent)?.parent;
            if parent == next {
                return Ok(());
            }

            parent = next;
        }
    }

    /// Builds the metadata for one device from the same locked registry view.
    fn device_info(&self, id: DevNodeId) -> Option<DeviceInfo> {
        self.record_info(id, self.records.get(&id)?)
    }

    /// Builds a snapshot using a record already held by the registry reader.
    fn record_info(&self, id: DevNodeId, record: &DevRecord) -> Option<DeviceInfo> {
        let DevfsData::Device { kind, .. } = &node_operations(&record.vnode).ok()?.data else {
            return None;
        };
        let mut components = Vec::new();
        let mut current = id;

        loop {
            let record = self.records.get(&current)?;

            if current == record.parent {
                break;
            }

            let parent = self.records.get(&record.parent)?;
            components.push(core::str::from_utf8(parent.ordered.get(&current)?).ok()?);
            current = record.parent;
        }

        let mut path = String::new();

        for component in components.into_iter().rev() {
            if !path.is_empty() {
                path.push('/');
            }
            path.push_str(component);
        }
        Some(DeviceInfo {
            id: id.get(),
            path,
            kind: kind.clone(),
        })
    }

    /// Withdraws an empty node from both indexes and updates its metadata.
    fn remove(&mut self, id: DevNodeId) -> Result<DevRecord> {
        let record = self.records.get(&id).ok_or(Error::NotFound)?;
        let parent = record.parent;
        let directory = record.vnode.kind() == VnodeKind::Directory;
        let vnode = record.vnode.clone();
        let parent = self.records.get_mut(&parent).ok_or(Error::Io)?;
        let name = parent.ordered.get(&id).cloned().ok_or(Error::Io)?;
        let parent_node = node_operations(&parent.vnode)?;
        let node = node_operations(&vnode)?;

        if directory {
            parent_node
                .links
                .try_update(Ordering::AcqRel, Ordering::Acquire, |links| {
                    (links > 2).then(|| links - 1)
                })
                .map_err(|_| Error::Io)?;
        }

        let mutation = parent.vnode.mutate_name(&name);
        parent.children.remove(&name);
        parent.ordered.remove(&id);
        parent_node.touch_modified();
        node.links.store(0, Ordering::Release);
        node.times.touch_changed();
        drop(mutation);

        self.records.remove(&id).ok_or(Error::Io)
    }
}

/// Preflights owner removal so no directory disappears with a foreign child.
fn validate_no_foreign_children(state: &DevfsState, owner: OwnerId) -> Result<()> {
    state
        .records
        .values()
        .filter(|record| record.owner == Some(owner))
        .try_for_each(|record| {
            if record.children.values().any(|child| {
                state
                    .records
                    .get(child)
                    .is_some_and(|child| child.owner != Some(owner))
            }) {
                return Err(Error::Busy);
            }

            Ok(())
        })
}

/// Returns the device number advertised by sysfs for this devfs vnode.
pub(crate) fn device_number(key: VnodeKey) -> Option<u64> {
    let filesystem = global().ok()?;

    if key.filesystem != filesystem.id {
        return None;
    }

    let device = filesystem
        .state
        .lock()
        .device_info(DevNodeId::new(key.node.get()))?;
    let (major, minor) = device.numbers();
    Some(
        (u64::from(major & 0xfff) << 8)
            | u64::from(minor & 0xff)
            | (u64::from(minor & !0xff) << 12)
            | (u64::from(major & !0xfff) << 32),
    )
}
