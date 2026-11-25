//! Kernel-owned device filesystem.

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

const DEVFS_NAME: &str = "devfs";
const ROOT_NODE_ID: u64 = 1;
const NODE_REVOKED: u64 = 1 << 63;
const NODE_OPEN_ONE: u64 = 1 << 32;
const NODE_OPEN_MASK: u64 = ((1 << 31) - 1) << 32;
const NODE_ACTIVE_MASK: u64 = u32::MAX as u64;

/// First readdir cursor value that refers to a real directory entry.
const DIRECTORY_CURSOR_BASE: u64 = 2;

/// Opaque token identifying the code that owns a devfs node.
///
/// The filesystem never interprets this value. It only uses it to decide which
/// nodes disappear when a module is unloaded, which keeps devfs independent
/// of the driver framework.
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
    const fn new(value: u64) -> Self {
        Self(value)
    }

    pub(crate) const fn from_raw(value: u64) -> Self {
        Self(value)
    }

    /// Returns the numeric identifier.
    pub const fn get(self) -> u64 {
        self.0
    }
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
    fn vnode_kind(&self) -> VnodeKind {
        match self {
            Self::Character => VnodeKind::CharacterDevice,
            Self::Block { .. } => VnodeKind::BlockDevice,
        }
    }
}

/// Drives a contiguous-buffer read across every page window of `sink`.
///
/// Device ABIs receive bounded kernel buffers; user frames never become
/// Rust slice references. Transfers stop at buffer and user-page boundaries. The first window keeps the
/// caller's flags so blocking devices behave normally; later windows add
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
        let mut window = sink
            .window(done, (total - done).min(buffer.len()))
            .map_err(|_| Error::InvalidArgument)?;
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
        let window = source
            .window(done, (total - done).min(buffer.len()))
            .map_err(|_| Error::InvalidArgument)?;
        if window.is_empty() {
            break;
        }
        let capacity = window.len();
        window.copy_to_slice(&mut buffer[..capacity]);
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

/// Mounted driver-managed filesystem.
pub struct Devfs {
    id: FilesystemId,
    next_node: AtomicU64,
    used_nodes: AtomicU64,
    generation: AtomicU64,
    state: Mutex<DevfsState>,
    root: Once<Vnode>,
}

struct DevfsState {
    records: BTreeMap<DevNodeId, DevRecord>,
}

struct DevRecord {
    owner: OwnerId,
    parent: DevNodeId,
    vnode: Vnode,
    kind: Option<DeviceNodeKind>,
    /// Name index used by lookup.
    children: BTreeMap<Arc<[u8]>, DevNodeId>,
    /// Identifier index used by readdir. Names are shared with `children`, and
    /// the ordering lets a batch resume from a cursor without scanning the
    /// whole directory.
    ordered: BTreeMap<DevNodeId, Arc<[u8]>>,
}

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

struct NodeActivity<'a> {
    lifecycle: &'a AtomicU64,
}

enum DevfsData {
    Directory,
    Device(Arc<dyn DeviceNodeOps>),
}

impl Drop for NodeActivity<'_> {
    fn drop(&mut self) {
        let _ = self
            .lifecycle
            .try_update(Ordering::Release, Ordering::Relaxed, |state| {
                (state & NODE_ACTIVE_MASK != 0).then(|| state - 1)
            });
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
        let root = filesystem.make_node(root_id, VnodeKind::Directory, 0o755, DevfsData::Directory);
        filesystem.state.lock().records.insert(
            root_id,
            DevRecord {
                owner: OwnerId::KERNEL,
                parent: root_id,
                vnode: root.clone(),
                kind: None,
                children: BTreeMap::new(),
                ordered: BTreeMap::new(),
            },
        );
        filesystem.used_nodes.store(1, Ordering::Release);
        filesystem.root.call_once(|| root);
        Ok(filesystem)
    }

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
            .filter_map(|(id, record)| {
                let kind = record.kind.as_ref()?;
                let mut components = Vec::new();
                let mut current = *id;
                while current != self.root_id() {
                    let entry = state.records.get(&current)?;
                    let parent = state.records.get(&entry.parent)?;
                    components.push(parent.ordered.get(&current)?.as_ref());
                    current = entry.parent;
                }
                let mut path = String::new();
                for component in components.iter().rev() {
                    if !path.is_empty() {
                        path.push('/');
                    }
                    path.push_str(core::str::from_utf8(component).ok()?);
                }
                Some(DeviceInfo {
                    id: id.get(),
                    path,
                    kind: kind.clone(),
                })
            })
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
        self.create_node(
            owner,
            parent,
            name,
            None,
            mode,
            DevfsData::Directory,
        )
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
            Some(kind),
            mode,
            DevfsData::Device(operations),
        )
    }

    /// Removes one empty, unopened node owned by a driver.
    pub fn remove_node(&self, owner: OwnerId, node: DevNodeId) -> Result<()> {
        let _namespace_mutation = super::namespace::mutation();
        if node == self.root_id() {
            return Err(Error::PermissionDenied);
        }
        let info = self
            .devices()
            .into_iter()
            .find(|device| device.id == node.get());
        let mut state = self.state.lock();
        let record = state.records.get(&node).ok_or(Error::NotFound)?;
        if record.owner != owner {
            return Err(Error::PermissionDenied);
        }
        if record.vnode.is_covered() {
            return Err(Error::Busy);
        }
        if !record.children.is_empty() {
            return Err(Error::NotEmpty);
        }
        let operations = node_operations(&record.vnode)?;
        operations.try_revoke()?;
        remove_record(&mut state, node)?;
        self.used_nodes.fetch_sub(1, Ordering::AcqRel);
        self.generation.fetch_add(1, Ordering::AcqRel);
        drop(state);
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

    pub(crate) fn vnode(&self, node: DevNodeId) -> Result<Vnode> {
        self.state
            .lock()
            .records
            .get(&node)
            .map(|record| record.vnode.clone())
            .ok_or(Error::NotFound)
    }

    /// Returns the names of every entry directly below `parent`.
    pub fn child_names(&self, parent: DevNodeId) -> Result<Vec<Arc<[u8]>>> {
        Ok(self
            .state
            .lock()
            .records
            .get(&parent)
            .ok_or(Error::NotFound)?
            .children
            .keys()
            .cloned()
            .collect())
    }

    /// Checks all owned nodes without revoking them or changing the namespace.
    pub(crate) fn can_remove_owner(&self, owner: OwnerId) -> Result<()> {
        let state = self.state.lock();
        validate_no_foreign_children(&state, owner)?;
        for record in state.records.values().filter(|record| record.owner == owner) {
            if record.vnode.is_covered()
                || node_operations(&record.vnode)?.lifecycle.load(Ordering::Acquire) != 0
            {
                return Err(Error::Busy);
            }
        }
        Ok(())
    }

    pub(crate) fn force_remove_owner(&self, owner: OwnerId) -> Result<()> {
        let _namespace_mutation = super::namespace::mutation();
        let devices = self.devices();
        let mut state = self.state.lock();
        validate_no_foreign_children(&state, owner)?;
        // Check every node before revoking any: partial revocation must not
        // leave mounted directories behind when unloading a driver fails.
        if state
            .records
            .values()
            .any(|record| record.owner == owner && record.vnode.is_covered())
        {
            return Err(Error::Busy);
        }
        for record in state
            .records
            .values()
            .filter(|record| record.owner == owner)
        {
            node_operations(&record.vnode)?.force_revoke();
        }
        let removed: Vec<_> = devices
            .into_iter()
            .filter(|device| {
                state
                    .records
                    .get(&DevNodeId::new(device.id))
                    .is_some_and(|record| record.owner == owner)
            })
            .collect();
        remove_owned_records(self, &mut state, owner)?;
        self.generation.fetch_add(1, Ordering::AcqRel);
        drop(state);
        for info in removed {
            super::sysfs::emit("remove", &info);
        }
        Ok(())
    }

    fn create_node(
        self: &Arc<Self>,
        owner: OwnerId,
        parent: DevNodeId,
        name: &[u8],
        kind: Option<DeviceNodeKind>,
        mode: u16,
        data: DevfsData,
    ) -> Result<DevNodeId> {
        path::validate_leaf_name(name)?;
        let _namespace_mutation = super::namespace::mutation();

        let mut state = self.state.lock();
        // The parent is validated before an identifier is consumed so that a
        // rejected request does not burn node numbers or build a vnode.
        let parent_record = state.records.get(&parent).ok_or(Error::NotFound)?;
        if parent_record.vnode.kind() != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }
        if parent_record.children.contains_key(name) {
            return Err(Error::AlreadyExists);
        }

        // Registration bypasses Vnode::create, but participates in the same
        // namecache sequence while the authoritative directory is locked.
        let parent_vnode = parent_record.vnode.clone();
        let _mutation = parent_vnode.mutate_name(name);
        let id = DevNodeId::new(self.next_node.fetch_add(1, Ordering::Relaxed));
        if id.get() == 0 {
            return Err(Error::NoSpace);
        }
        let vnode_kind = kind.as_ref().map_or(VnodeKind::Directory, DeviceNodeKind::vnode_kind);
        let vnode = self.make_node(id, vnode_kind, mode, data);
        if kind.is_none() {
            node_operations(&parent_record.vnode)?
                .links
                .fetch_add(1, Ordering::AcqRel);
        }

        let parent_record = state.records.get_mut(&parent).ok_or(Error::NotFound)?;
        let name = Arc::<[u8]>::from(name);
        parent_record.children.insert(name.clone(), id);
        parent_record.ordered.insert(id, name);
        state.records.insert(
            id,
            DevRecord {
                owner,
                parent,
                vnode,
                kind,
                children: BTreeMap::new(),
                ordered: BTreeMap::new(),
            },
        );
        self.used_nodes.fetch_add(1, Ordering::AcqRel);
        self.generation.fetch_add(1, Ordering::AcqRel);
        drop(state);
        if vnode_kind != VnodeKind::Directory
            && let Some(info) = self
                .devices()
                .into_iter()
                .find(|device| device.id == id.get())
        {
            super::sysfs::emit("add", &info);
        }
        Ok(id)
    }

    fn make_node(
        self: &Arc<Self>,
        id: DevNodeId,
        kind: VnodeKind,
        mode: u16,
        data: DevfsData,
    ) -> Vnode {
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
                permissions: IrqSpinLock::new(Permissions::root(mode)),
                links: AtomicU64::new(links),
                times: FileTimes::new(),
                lifecycle: AtomicU64::new(0),
                data,
            }),
        )
    }
}

fn remove_owned_records(filesystem: &Devfs, state: &mut DevfsState, owner: OwnerId) -> Result<()> {
    let mut nodes: Vec<_> = state
        .records
        .iter()
        .filter(|(_, record)| record.owner == owner)
        .map(|(id, _)| *id)
        .collect();
    nodes.sort_unstable_by_key(|node| core::cmp::Reverse(node.get()));
    for node in nodes {
        remove_record(state, node)?;
        filesystem.used_nodes.fetch_sub(1, Ordering::AcqRel);
    }
    Ok(())
}

impl FileSystem for Devfs {
    fn id(&self) -> FilesystemId {
        self.id
    }

    fn name(&self) -> &'static str {
        DEVFS_NAME
    }

    fn root(&self) -> Vnode {
        self.root
            .get()
            .cloned()
            .expect("devfs: root not initialized")
    }

    fn statfs(&self) -> StatFs {
        StatFs {
            // Native devfs, distinct from Linux's tmpfs-backed devtmpfs.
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
    fn filesystem(&self) -> Result<Arc<Devfs>> {
        self.filesystem.upgrade().ok_or(Error::Io)
    }

    fn device_operations(&self) -> Result<&Arc<dyn DeviceNodeOps>> {
        match &self.data {
            DevfsData::Device(operations) => Ok(operations),
            DevfsData::Directory => Err(Error::IsDirectory),
        }
    }

    fn touch_accessed(&self) {
        self.times.touch_accessed();
    }

    fn touch_modified(&self) {
        self.times.touch_modified();
    }

    /// Reports why a namespace mutation cannot be performed.
    ///
    /// Only drivers may change this namespace, so a directory here rejects the
    /// request rather than claiming it is not a directory.
    fn reject_mutation<T>(&self) -> Result<T> {
        self.ensure_live()?;
        if self.kind != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }
        Err(Error::PermissionDenied)
    }

    fn ensure_live(&self) -> Result<()> {
        if self.lifecycle.load(Ordering::Acquire) & NODE_REVOKED != 0 {
            return Err(Error::NotFound);
        }
        Ok(())
    }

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

    fn mark_closed(&self) {
        let _ = self
            .lifecycle
            .try_update(Ordering::AcqRel, Ordering::Acquire, |state| {
                (state & NODE_OPEN_MASK != 0).then(|| state - NODE_OPEN_ONE)
            });
    }

    fn try_revoke(&self) -> Result<()> {
        self.lifecycle
            .compare_exchange(0, NODE_REVOKED, Ordering::AcqRel, Ordering::Acquire)
            .map(|_| ())
            .map_err(|_| Error::Busy)
    }

    fn force_revoke(&self) {
        self.lifecycle.fetch_or(NODE_REVOKED, Ordering::AcqRel);
    }
}

impl VnodeOps for DevfsNode {
    fn as_any(&self) -> &dyn Any {
        self
    }

    fn initial_offset(&self, _vnode: &Vnode, file_context: usize, flags: u32) -> Result<u64> {
        match &self.data {
            DevfsData::Directory => {
                self.ensure_live()?;
                Ok(0)
            }
            DevfsData::Device(operations) => {
                let _activity = self.begin_activity()?;
                operations.initial_offset(file_context, flags)
            }
        }
    }

    fn open(&self, _vnode: &Vnode, flags: u32) -> Result<usize> {
        if matches!(&self.data, DevfsData::Directory) {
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

    fn close(&self, _vnode: &Vnode, file_context: usize, flags: u32) {
        if matches!(&self.data, DevfsData::Directory) {
            self.mark_closed();
            return;
        }
        // A revoked node still owes the driver its close callback, otherwise a
        // forced driver removal leaks whatever the open reserved. The activity
        // count is raised directly so revocation cannot block the release.
        self.lifecycle.fetch_add(1, Ordering::AcqRel);
        if let Ok(operations) = self.device_operations() {
            operations.close(file_context, flags);
        }
        self.lifecycle.fetch_sub(1, Ordering::AcqRel);
        self.mark_closed();
    }

    fn create(
        &self,
        _directory: &Vnode,
        _name: &[u8],
        _kind: CreateKind,
        _permissions: Permissions,
    ) -> Result<Vnode> {
        self.reject_mutation()
    }

    fn link(&self, _directory: &Vnode, _name: &[u8], _target: &Vnode) -> Result<()> {
        self.reject_mutation()
    }

    fn unlink(&self, _directory: &Vnode, _name: &[u8], _remove_directory: bool) -> Result<()> {
        self.reject_mutation()
    }

    fn rename(
        &self,
        _source_directory: &Vnode,
        _source_name: &[u8],
        _target_directory: &Vnode,
        _target_name: &[u8],
    ) -> Result<()> {
        self.reject_mutation()
    }

    fn getattr(&self, vnode: &Vnode) -> Result<VnodeAttr> {
        self.ensure_live()?;
        let size = match &self.data {
            DevfsData::Directory => 0,
            DevfsData::Device(operations) => {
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

    fn setattr(&self, _vnode: &Vnode, attr: SetAttr) -> Result<()> {
        self.ensure_live()?;
        if attr.size.is_some() {
            return Err(Error::Unsupported);
        }
        self.permissions.lock().update(attr);
        self.times.update(attr);
        Ok(())
    }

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

    fn read_at(&self, vnode: &Vnode, offset: u64, sink: &mut IoSink<'_>) -> Result<usize> {
        self.read_at_with_flags(vnode, 0, offset, sink, 0)
    }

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

    fn write_at(&self, vnode: &Vnode, offset: u64, source: &IoSource<'_>) -> Result<usize> {
        self.write_at_with_flags(vnode, 0, offset, source, 0)
    }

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

    fn poll(
        &self,
        _vnode: &Vnode,
        file_context: usize,
        offset: u64,
        events: PollEvents,
        flags: u32,
    ) -> Result<PollEvents> {
        match &self.data {
            DevfsData::Directory => {
                self.ensure_live()?;
                let flags = crate::fs::OpenFlags::from_bits_retain(flags);
                Ok(if flags.contains(crate::fs::OpenFlags::READ) {
                    events & (PollEvents::IN | PollEvents::RDNORM)
                } else {
                    PollEvents::empty()
                })
            }
            DevfsData::Device(operations) => {
                let _activity = self.begin_activity()?;
                operations.poll(file_context, offset, events, flags)
            }
        }
    }

    fn poll_events<'a>(
        &'a self,
        _vnode: &Vnode,
        file_context: usize,
        events: PollEvents,
        output: &mut Vec<EventSource<'a>>,
    ) -> bool {
        match &self.data {
            DevfsData::Directory => false,
            DevfsData::Device(operations) => {
                let Ok(_activity) = self.begin_activity() else {
                    return false;
                };
                operations.poll_events(file_context, events, output)
            }
        }
    }

    fn terminal_state(&self, _vnode: &Vnode) -> Option<TerminalState> {
        match &self.data {
            DevfsData::Directory => None,
            DevfsData::Device(operations) => operations.terminal_state(),
        }
    }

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

    fn fsync(&self, _vnode: &Vnode) -> Result<()> {
        match &self.data {
            DevfsData::Directory => self.ensure_live(),
            DevfsData::Device(operations) => {
                let _activity = self.begin_activity()?;
                operations.sync()
            }
        }
    }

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

pub(crate) fn mount_global() -> Result<()> {
    let filesystem = Devfs::new()?;
    // Userspace cannot mutate the driver-owned device namespace. Reserve the
    // shared-memory mount point here, before any device modules are published.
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

/// Attaches the existing device filesystem below a replacement root.
pub(crate) fn remount_global() -> Result<()> {
    let filesystem: Arc<dyn FileSystem> = global()?.clone();
    super::mount(b"/dev", filesystem)?;
    Ok(())
}

// PTY nodes have fixed names. Their metadata is reset for each allocation.
pub(crate) fn reset_pty_permissions(vnode: &Vnode, uid: u32, gid: u32) -> Result<()> {
    let _mutation = super::namespace::topology();
    vnode.setattr(SetAttr {
        mode: Some(0o620),
        uid: Some(uid),
        gid: Some(gid),
        ..Default::default()
    })
}

fn node_operations(vnode: &Vnode) -> Result<&DevfsNode> {
    vnode.operations_as::<DevfsNode>().ok_or(Error::CrossDevice)
}

fn remove_record(state: &mut DevfsState, node: DevNodeId) -> Result<()> {
    let record = state.records.remove(&node).ok_or(Error::NotFound)?;
    if let Some(parent) = state.records.get_mut(&record.parent) {
        let name = parent.ordered.remove(&node).or_else(|| {
            parent
                .children
                .iter()
                .find(|(_, child)| **child == node)
                .map(|(name, _)| name.clone())
        });
        if let Some(name) = name {
            let _mutation = parent.vnode.mutate_name(&name);
            parent.children.remove(&name);
        }
        if record.vnode.kind() == VnodeKind::Directory {
            let operations = node_operations(&parent.vnode)?;
            operations
                .links
                .try_update(Ordering::AcqRel, Ordering::Acquire, |links| {
                    (links > 2).then(|| links - 1)
                })
                .map_err(|_| Error::Io)?;
        }
    }
    Ok(())
}

fn validate_no_foreign_children(state: &DevfsState, owner: OwnerId) -> Result<()> {
    state
        .records
        .values()
        .filter(|record| record.owner == owner)
        .try_for_each(|record| {
            if record.children.values().any(|child| {
                state
                    .records
                    .get(child)
                    .is_some_and(|child| child.owner != owner)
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
        .devices()
        .into_iter()
        .find(|device| device.id == key.node.get())?;
    let (major, minor) = device.numbers();
    Some(
        (u64::from(major & 0xfff) << 8)
            | u64::from(minor & 0xff)
            | (u64::from(minor & !0xff) << 12)
            | (u64::from(major & !0xfff) << 32),
    )
}
