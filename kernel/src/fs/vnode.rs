//! Filesystem-independent vnode and filesystem contracts.
//!
//! A filesystem must return the same active vnode for a given identity. The
//! VFS uses that identity for name caching, mapping reuse, mount coverage, and
//! watch notifications. Backend callbacks own filesystem-specific data and
//! locking. The generic vnode invokes callbacks without holding its cache locks.

use crate::sys::event::EventSource;

use alloc::{
    boxed::Box,
    sync::{Arc, Weak},
    vec::Vec,
};
use core::{
    any::Any,
    fmt,
    sync::atomic::{AtomicU64, Ordering},
};

use bitflags::bitflags;

use crate::{
    mem::{IoSink, IoSource, ObjectKind, VmObject},
    sys::{clock, smp::IrqSpinLock},
};

use super::error::{Error, Result};

static NEXT_FILESYSTEM_ID: AtomicU64 = AtomicU64::new(1);

/// Unique identifier for one mounted filesystem instance.
#[derive(Copy, Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct FilesystemId(u64);

impl FilesystemId {
    /// Allocates a new globally unique filesystem identifier.
    pub(crate) fn allocate() -> Self {
        Self(NEXT_FILESYSTEM_ID.fetch_add(1, Ordering::Relaxed))
    }

    /// Returns the numeric identifier.
    pub const fn get(self) -> u64 {
        self.0
    }
}

/// Filesystem-local node number.
#[derive(Copy, Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct NodeId(u64);

impl NodeId {
    /// Creates a node identifier from a filesystem-provided number.
    pub const fn new(value: u64) -> Self {
        Self(value)
    }

    /// Returns the numeric node identifier.
    pub const fn get(self) -> u64 {
        self.0
    }
}

/// Stable identity of a vnode across the VFS namespace.
#[derive(Copy, Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct VnodeKey {
    /// Filesystem instance containing the node.
    pub filesystem: FilesystemId,
    /// Filesystem-local node number.
    pub node: NodeId,
}

/// Filesystem-independent vnode type.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum VnodeKind {
    /// Regular byte-addressable file.
    Regular,
    /// Directory containing named children.
    Directory,
    /// Symbolic link containing another path.
    Symlink,
    /// Character device.
    CharacterDevice,
    /// Block device.
    BlockDevice,
    /// Named pipe.
    Fifo,
    /// Local socket endpoint.
    Socket,
}

bitflags! {
    /// Readiness events used by descriptor polling.
    #[derive(Copy, Clone, Debug, Eq, PartialEq)]
    pub struct PollEvents: u16 {
        /// Data can be read without blocking.
        const IN = 0x0001;
        /// Exceptional data is available.
        const PRI = 0x0002;
        /// Data can be written without blocking.
        const OUT = 0x0004;
        /// An asynchronous error is pending.
        const ERR = 0x0008;
        /// The peer has closed its endpoint.
        const HUP = 0x0010;
        /// The descriptor is invalid.
        const NVAL = 0x0020;
        /// Normal data can be read without blocking.
        const RDNORM = 0x0040;
        /// Priority data can be read without blocking.
        const RDBAND = 0x0080;
        /// Normal data can be written without blocking.
        const WRNORM = 0x0100;
        /// Priority data can be written without blocking.
        const WRBAND = 0x0200;
        /// The peer has shut down its write direction.
        const RDHUP = 0x2000;
    }
}

/// Metadata returned for a vnode.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub struct VnodeAttr {
    /// Stable vnode identity.
    pub key: VnodeKey,
    /// Node type.
    pub kind: VnodeKind,
    /// Logical byte size.
    pub size: u64,
    /// Number of directory links.
    pub links: u64,
    /// Unix-style permission and type-independent mode bits.
    pub mode: u16,
    /// User ID of the inode owner.
    pub uid: u32,
    /// Group ID of the inode.
    pub gid: u32,
    /// Access timestamp in nanoseconds since the Unix epoch.
    pub accessed_ns: i64,
    /// Content modification timestamp in nanoseconds since the Unix epoch.
    pub modified_ns: i64,
    /// Metadata change timestamp in nanoseconds since the Unix epoch.
    pub changed_ns: i64,
}

/// Mode and ownership assigned before an inode is linked into its directory.
#[derive(Clone, Copy)]
pub struct Permissions {
    /// Mode bits assigned at creation.
    pub mode: u16,
    /// User ID of the inode owner.
    pub uid: u32,
    /// Group ID of the inode.
    pub gid: u32,
}

impl Permissions {
    /// Creates initial metadata for a root-owned inode.
    pub const fn root(mode: u16) -> Self {
        Self {
            mode,
            uid: 0,
            gid: 0,
        }
    }

    /// Applies metadata fields supplied by the caller and preserves omitted fields.
    pub(super) fn update(&mut self, attr: SetAttr) {
        if let Some(mode) = attr.mode {
            self.mode = mode & 0o7777;
        }

        if let Some(uid) = attr.uid {
            self.uid = uid;
        }

        if let Some(gid) = attr.gid {
            self.gid = gid;
        }
    }
}

/// Optional metadata changes requested by the caller.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub struct SetAttr {
    /// New file size, if truncation is requested.
    pub size: Option<u64>,
    /// New permission bits.
    pub mode: Option<u16>,
    /// New user ID of the inode owner.
    pub uid: Option<u32>,
    /// New group ID of the inode.
    pub gid: Option<u32>,
    /// New access time in nanoseconds since the Unix epoch.
    pub accessed_ns: Option<i64>,
    /// New modification time in nanoseconds since the Unix epoch.
    pub modified_ns: Option<i64>,
}

/// Timestamps for in-memory vnodes, published together when metadata changes.
#[derive(Clone, Copy)]
pub(super) struct Timestamps {
    pub(super) accessed_ns: i64,
    pub(super) modified_ns: i64,
    pub(super) changed_ns: i64,
}

/// Serializes explicit timestamp changes with access and modification updates.
pub(super) struct FileTimes(IrqSpinLock<Timestamps>);

impl FileTimes {
    /// Initializes access, modification, and change times to the current time.
    pub(super) fn new() -> Self {
        let now = Self::now();
        Self(IrqSpinLock::new(Timestamps {
            accessed_ns: now,
            modified_ns: now,
            changed_ns: now,
        }))
    }

    /// Returns realtime in nanoseconds within the VFS timestamp range.
    pub(super) fn now() -> i64 {
        i64::try_from(clock::realtime_ns()).unwrap_or(i64::MAX)
    }

    /// Reads the access, modification, and change timestamps.
    pub(super) fn snapshot(&self) -> Timestamps {
        *self.0.lock()
    }

    /// Records a successful access using the realtime clock.
    pub(super) fn touch_accessed(&self) {
        self.0.lock().accessed_ns = Self::now();
    }

    /// Records modification and metadata change at the same time.
    pub(super) fn touch_modified(&self) {
        let mut times = self.0.lock();
        let now = Self::now();
        times.modified_ns = now;
        times.changed_ns = now;
    }

    /// Applies metadata fields supplied by the caller and preserves omitted fields.
    pub(super) fn update(&self, attr: SetAttr) {
        if attr.mode.is_none()
            && attr.uid.is_none()
            && attr.gid.is_none()
            && attr.accessed_ns.is_none()
            && attr.modified_ns.is_none()
        {
            return;
        }

        let mut times = self.0.lock();

        if let Some(accessed) = attr.accessed_ns {
            times.accessed_ns = accessed;
        }

        if let Some(modified) = attr.modified_ns {
            times.modified_ns = modified;
        }
        times.changed_ns = Self::now();
    }

    /// Records a metadata change using the realtime clock.
    pub(super) fn touch_changed(&self) {
        self.0.lock().changed_ns = Self::now();
    }
}

/// Caller metadata supplied to device-control operations.
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub struct IoctlContext {
    /// Process issuing the operation.
    pub process_id: usize,
    /// Process group of the caller.
    pub process_group: i32,
    /// Session containing the caller.
    pub session_id: i32,
    /// Whether the caller is its session leader.
    pub is_session_leader: bool,
}

/// Job-control state exposed by terminal vnodes.
#[derive(Copy, Clone)]
pub struct TerminalState {
    /// Session that owns the controlling terminal.
    pub session: i32,
    /// Foreground process group.
    pub foreground_group: i32,
    /// Whether background writes should stop their process group.
    pub stop_background_output: bool,
}

/// Node type requested from a directory create operation.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum CreateKind {
    /// Create an empty regular file.
    Regular,
    /// Create an empty directory.
    Directory,
    /// Create a symbolic link containing the supplied target.
    Symlink(Vec<u8>),
    /// Create a local socket rendezvous inode, without file data.
    Socket,
    /// Create a named byte pipe.
    Fifo,
}

/// One directory entry returned by `readdir`.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct DirEntry {
    /// Entry name, excluding `.` and `..` path separators.
    ///
    /// Shared with the filesystem's name index so listing a directory does not
    /// copy every name.
    pub name: Arc<[u8]>,
    /// Stable target identity.
    pub key: VnodeKey,
    /// Target vnode type.
    pub kind: VnodeKind,
    /// Cursor that resumes iteration directly after this entry.
    pub offset: u64,
}

/// Filesystem capacity and usage snapshot.
#[derive(Copy, Clone, Debug, Default, Eq, PartialEq)]
pub struct StatFs {
    /// Stable filesystem format identifier reported to userspace.
    pub filesystem_type: u64,
    /// Unit used for filesystem capacity accounting.
    pub block_size: u64,
    /// Total addressable bytes.
    pub total_bytes: u64,
    /// Currently allocated bytes.
    pub used_bytes: u64,
    /// Maximum node count.
    pub total_nodes: u64,
    /// Currently allocated node count.
    pub used_nodes: u64,
}

/// Mounted filesystem implementation.
pub trait FileSystem: Send + Sync {
    /// Returns this filesystem instance's stable identifier.
    fn id(&self) -> FilesystemId;

    /// Returns a short human-readable filesystem type name.
    fn name(&self) -> &str;

    /// Returns the filesystem root vnode.
    fn root(&self) -> Vnode;

    /// Returns a capacity and usage snapshot.
    fn statfs(&self) -> StatFs;

    /// Whether this implementation rejects persistent namespace and data writes.
    fn read_only(&self) -> bool {
        false
    }

    /// Flushes filesystem state. Memory-only filesystems may return success.
    fn sync(&self) -> Result<()> {
        Ok(())
    }
}

/// Shared filesystem reference stored by a mount.
pub type FileSystemRef = Arc<dyn FileSystem>;

/// Filesystem-specific operations behind a generic vnode.
pub(crate) trait VnodeOps: Any + Send + Sync {
    /// Supports checked downcasting by the owning filesystem.
    fn as_any(&self) -> &dyn Any;

    /// Returns the initial byte offset for a new open file description.
    fn initial_offset(&self, _vnode: &Vnode, _file_context: usize, _flags: u32) -> Result<u64> {
        Ok(0)
    }

    /// Notifies the filesystem that an open file description was created.
    fn open(&self, _vnode: &Vnode, _flags: u32) -> Result<usize> {
        Ok(0)
    }

    /// Notifies the filesystem that an open file description was destroyed.
    fn close(&self, _vnode: &Vnode, _file_context: usize, _flags: u32) {}

    /// Returns current vnode metadata.
    fn getattr(&self, vnode: &Vnode) -> Result<VnodeAttr>;

    /// Applies supported metadata changes.
    fn setattr(&self, _vnode: &Vnode, _attr: SetAttr) -> Result<()> {
        Err(Error::Unsupported)
    }

    /// Looks up one direct child.
    fn lookup(&self, _directory: &Vnode, _name: &[u8]) -> Result<Vnode> {
        Err(Error::NotDirectory)
    }

    /// Whether component hits and misses remain valid until a VFS mutation.
    /// Live namespaces such as procfs change outside the VFS mutation path.
    fn cache_names(&self) -> bool {
        true
    }

    /// Returns the logical parent directory.
    fn parent(&self, _directory: &Vnode) -> Result<Vnode> {
        Err(Error::NotDirectory)
    }

    /// Creates a direct child.
    fn create(
        &self,
        _directory: &Vnode,
        _name: &[u8],
        _kind: CreateKind,
        _permissions: Permissions,
    ) -> Result<Vnode> {
        Err(Error::NotDirectory)
    }

    /// Adds another directory link to an existing non-directory vnode.
    fn link(&self, _directory: &Vnode, _name: &[u8], _target: &Vnode) -> Result<()> {
        Err(Error::NotDirectory)
    }

    /// Removes one direct child.
    fn unlink(&self, _directory: &Vnode, _name: &[u8], _remove_directory: bool) -> Result<()> {
        Err(Error::NotDirectory)
    }

    /// Atomically moves or replaces a directory entry.
    fn rename(
        &self,
        _source_directory: &Vnode,
        _source_name: &[u8],
        _target_directory: &Vnode,
        _target_name: &[u8],
    ) -> Result<()> {
        Err(Error::NotDirectory)
    }

    /// Reads file data at an explicit byte offset.
    fn read_at(&self, vnode: &Vnode, offset: u64, sink: &mut IoSink<'_>) -> Result<usize> {
        if vnode.kind() == VnodeKind::Directory {
            return Err(Error::IsDirectory);
        }

        // Default buffered reads use exactly the object installed in mmap.
        // Device and stream providers override this method. Regular files only
        // need to supply their pager through memory_object.
        vnode
            .memory_object()?
            .read_into(offset, sink)
            .map_err(Error::from)
    }

    /// Snapshots an executable's contents together with its metadata.
    ///
    /// Writable filesystems must serialize this snapshot against modification
    /// and revoke set-ID bits before granting writable mappings.
    fn read_executable(&self, vnode: &Vnode) -> Result<(VnodeAttr, Vec<u8>)> {
        let attrs = self.getattr(vnode)?;
        let size = usize::try_from(attrs.size).map_err(|_| Error::FileTooLarge)?;
        let mut bytes = Vec::new();
        bytes
            .try_reserve_exact(size)
            .map_err(|_| Error::OutOfMemory)?;
        bytes.resize(size, 0);
        let mut offset = 0;

        while offset < size {
            let read = self.read_at(
                vnode,
                offset as u64,
                &mut IoSink::kernel(&mut bytes[offset..]),
            )?;

            if read == 0 {
                return Err(Error::Io);
            }
            offset += read;
        }

        Ok((attrs, bytes))
    }

    /// Retains metadata restrictions for the lifetime of a shared writable mapping.
    fn begin_shared_write(&self) -> Result<Option<Arc<()>>> {
        Ok(None)
    }

    /// Reads file data with the originating open flags.
    fn read_at_with_flags(
        &self,
        vnode: &Vnode,
        _file_context: usize,
        offset: u64,
        sink: &mut IoSink<'_>,
        _flags: u32,
    ) -> Result<usize> {
        self.read_at(vnode, offset, sink)
    }

    /// Writes file data at an explicit byte offset.
    fn write_at(&self, _vnode: &Vnode, _offset: u64, _source: &IoSource<'_>) -> Result<usize> {
        Err(Error::IsDirectory)
    }

    /// Writes file data with the originating open flags.
    fn write_at_with_flags(
        &self,
        vnode: &Vnode,
        _file_context: usize,
        offset: u64,
        source: &IoSource<'_>,
        _flags: u32,
    ) -> Result<usize> {
        self.write_at(vnode, offset, source)
    }

    /// Returns events that are immediately ready for this open file.
    fn poll(
        &self,
        vnode: &Vnode,
        _file_context: usize,
        _offset: u64,
        events: PollEvents,
        flags: u32,
    ) -> Result<PollEvents> {
        let flags = super::file::OpenFlags::from_bits_retain(flags);
        let mut supported = PollEvents::empty();

        if flags.contains(super::file::OpenFlags::READ)
            && matches!(vnode.kind(), VnodeKind::Regular | VnodeKind::Directory)
        {
            supported |= PollEvents::IN | PollEvents::RDNORM;
        }

        if flags.contains(super::file::OpenFlags::WRITE) && vnode.kind() == VnodeKind::Regular {
            supported |= PollEvents::OUT | PollEvents::WRNORM;
        }

        Ok(events & supported)
    }

    /// Appends events that can wake a readiness rescan.
    fn poll_events<'a>(
        &'a self,
        _vnode: &Vnode,
        _file_context: usize,
        _events: PollEvents,
        _output: &mut Vec<EventSource<'a>>,
    ) -> bool {
        false
    }

    /// Returns terminal job-control state when this vnode is a TTY.
    fn terminal_state(&self, _vnode: &Vnode) -> Option<TerminalState> {
        None
    }

    /// Appends bytes atomically and returns `(written, new_offset)`.
    fn append(&self, _vnode: &Vnode, _source: &IoSource<'_>) -> Result<(usize, u64)> {
        Err(Error::Unsupported)
    }

    /// Changes a regular file's logical size.
    fn truncate(&self, _vnode: &Vnode, _size: u64) -> Result<()> {
        Err(Error::IsDirectory)
    }

    /// Returns the unified page-cache object used by both I/O and mappings.
    ///
    /// Implementations must return the same [`ObjectKind::Vnode`] object for
    /// the active vnode. It exposes the bytes used by `read_at` and `write_at`.
    fn memory_object(&self, _vnode: &Vnode) -> Result<Arc<VmObject>> {
        Err(Error::Unsupported)
    }

    /// Resolves a file mapping, including device-specific mmap offsets.
    fn mapping_object(
        &self,
        vnode: &Vnode,
        _file_context: usize,
        offset: u64,
        length: u64,
    ) -> Result<(Arc<VmObject>, u64)> {
        offset.checked_add(length).ok_or(Error::InvalidArgument)?;
        Ok((vnode.memory_object()?, offset))
    }

    /// Reads a symbolic-link target.
    fn readlink(&self, _vnode: &Vnode) -> Result<Box<[u8]>> {
        Err(Error::InvalidArgument)
    }

    /// Resolves a kernel-owned link directly to a retained path anchor.
    /// Ordinary symbolic links return `None` and are read as bytes.
    fn path_link(&self, _vnode: &Vnode) -> Result<Option<super::vfs::PathAnchor>> {
        Ok(None)
    }

    /// Reads directory entries beginning at `cursor`.
    fn readdir(
        &self,
        _directory: &Vnode,
        _cursor: u64,
        _maximum: usize,
    ) -> Result<(Vec<DirEntry>, u64)> {
        Err(Error::NotDirectory)
    }

    /// Flushes vnode state.
    fn fsync(&self, _vnode: &Vnode) -> Result<()> {
        Ok(())
    }

    /// Performs a filesystem- or device-specific control operation.
    fn ioctl(
        &self,
        _vnode: &Vnode,
        _file_context: usize,
        _context: IoctlContext,
        _request: u64,
        _value: u64,
        _argument: &mut [u8],
    ) -> Result<u64> {
        Err(Error::NotTty)
    }
}

/// Shared vnode identity, backend callbacks, and VFS-owned cache state.
struct VnodeInner {
    key: VnodeKey,
    kind: VnodeKind,
    operations: Box<dyn VnodeOps>,
    names: super::namecache::Sequence,
    covers: AtomicU64,
}

/// Filesystem-independent handle to one active node.
///
/// The `Arc` count is the vnode use count from the vnode architecture. A
/// filesystem must return clones of the same `Vnode` for the same active node.
#[derive(Clone)]
pub struct Vnode {
    inner: Arc<VnodeInner>,
}

impl Vnode {
    /// Creates a generic vnode around filesystem-private operations.
    pub(crate) fn new(key: VnodeKey, kind: VnodeKind, operations: Box<dyn VnodeOps>) -> Self {
        Self {
            inner: Arc::new(VnodeInner {
                key,
                kind,
                operations,
                names: super::namecache::Sequence::new(),
                covers: AtomicU64::new(0),
            }),
        }
    }

    /// Returns stable vnode identity.
    pub fn key(&self) -> VnodeKey {
        self.inner.key
    }

    /// Returns the vnode type without invoking the filesystem.
    pub fn kind(&self) -> VnodeKind {
        self.inner.kind
    }

    /// Mount-table hint for the active vnode. Namespace writers publish it
    /// under their lock. False avoids touching the global table during walks.
    pub(super) fn is_covered(&self) -> bool {
        self.inner.covers.load(Ordering::Acquire) != 0
    }

    /// Publishes another mount over the vnode with the namespace table locked.
    pub(super) fn add_cover(&self) {
        self.inner.covers.fetch_add(1, Ordering::Release);
    }

    /// Withdraws one covering mount with the namespace table locked.
    pub(super) fn remove_cover(&self) {
        let previous = self.inner.covers.fetch_sub(1, Ordering::Release);
        debug_assert!(previous != 0);
    }

    /// Adds the directory bit for inode-specific notifications.
    fn inotify_mask(&self, mask: u32) -> u32 {
        mask | if self.kind() == VnodeKind::Directory {
            crate::proc::inotify::IN_ISDIR
        } else {
            0
        }
    }

    /// Creates a non-owning vnode reference.
    pub fn downgrade(&self) -> VnodeWeak {
        VnodeWeak {
            inner: Arc::downgrade(&self.inner),
        }
    }

    /// Returns current vnode metadata.
    pub fn getattr(&self) -> Result<VnodeAttr> {
        self.inner.operations.getattr(self)
    }

    /// Asks the backend for the initial offset of an accepted open.
    pub(crate) fn initial_offset(&self, file_context: usize, flags: u32) -> Result<u64> {
        self.inner
            .operations
            .initial_offset(self, file_context, flags)
    }

    /// Applies supported metadata changes.
    pub fn setattr(&self, attr: SetAttr) -> Result<()> {
        self.inner.operations.setattr(self, attr)?;
        crate::proc::inotify::notify(
            self.key(),
            self.inotify_mask(crate::proc::inotify::IN_ATTRIB),
            0,
            None,
        );

        Ok(())
    }

    /// Looks up one direct child.
    pub(super) fn lookup(&self, name: &[u8]) -> Result<Self> {
        if self.kind() != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }

        if name == b"." {
            return Ok(self.clone());
        }

        if name == b".." {
            return self.parent();
        }
        super::path::validate_leaf_name(name)?;

        if !self.inner.operations.cache_names() {
            return self.inner.operations.lookup(self, name);
        }
        super::namecache::lookup(self, name, &self.inner.names, || {
            self.inner.operations.lookup(self, name)
        })
    }

    /// Gates namecache publication while a backend changes this directory.
    pub(crate) fn mutate_name(&self, name: &[u8]) -> super::namecache::Mutation<'_> {
        self.inner.names.write(self.key(), name)
    }

    /// Returns the logical parent directory.
    pub(super) fn parent(&self) -> Result<Self> {
        self.inner.operations.parent(self)
    }

    /// Creates a direct child.
    pub(super) fn create(
        &self,
        name: &[u8],
        kind: CreateKind,
        permissions: Permissions,
    ) -> Result<Self> {
        let mutation = self.mutate_name(name);
        let child = self
            .inner
            .operations
            .create(self, name, kind, permissions)?;
        drop(mutation);
        let mask = crate::proc::inotify::IN_CREATE
            | if child.kind() == VnodeKind::Directory {
                crate::proc::inotify::IN_ISDIR
            } else {
                0
            };
        crate::proc::inotify::notify(self.key(), mask, 0, Some(name));

        Ok(child)
    }

    /// Adds a hard link in this directory.
    pub(super) fn link(&self, name: &[u8], target: &Self) -> Result<()> {
        let mutation = self.mutate_name(name);
        self.inner.operations.link(self, name, target)?;
        drop(mutation);
        crate::proc::inotify::notify(self.key(), crate::proc::inotify::IN_CREATE, 0, Some(name));
        crate::proc::inotify::notify(target.key(), crate::proc::inotify::IN_ATTRIB, 0, None);

        Ok(())
    }

    /// Removes one direct child.
    pub(super) fn unlink(&self, name: &[u8], remove_directory: bool) -> Result<()> {
        // The target is resolved only to describe the event, so the extra
        // lookup is skipped when nothing is watching.
        let target = crate::proc::inotify::is_watching()
            .then(|| self.lookup(name).ok())
            .flatten();
        let mutation = self.mutate_name(name);
        self.inner.operations.unlink(self, name, remove_directory)?;
        drop(mutation);
        let Some(target) = target else {
            return Ok(());
        };

        let directory_flag = if target.kind() == VnodeKind::Directory {
            crate::proc::inotify::IN_ISDIR
        } else {
            0
        };
        crate::proc::inotify::notify(
            self.key(),
            crate::proc::inotify::IN_DELETE | directory_flag,
            0,
            Some(name),
        );
        target.notify_unlinked(directory_flag);

        Ok(())
    }

    /// Atomically renames a direct child.
    pub(super) fn rename(
        &self,
        source_name: &[u8],
        target_directory: &Self,
        target_name: &[u8],
    ) -> Result<()> {
        // Both vnodes are resolved only to describe the event pair.
        let watching = crate::proc::inotify::is_watching();
        let source = watching.then(|| self.lookup(source_name).ok()).flatten();
        let replaced = watching
            .then(|| target_directory.lookup(target_name).ok())
            .flatten();
        let source_mutation = self.mutate_name(source_name);
        let target_mutation = target_directory.mutate_name(target_name);
        self.inner
            .operations
            .rename(self, source_name, target_directory, target_name)?;
        drop(target_mutation);
        drop(source_mutation);
        let Some(source) = source else {
            return Ok(());
        };

        if replaced.as_ref() == Some(&source) {
            return Ok(());
        }

        let cookie = crate::proc::inotify::next_cookie();
        let directory_flag = if source.kind() == VnodeKind::Directory {
            crate::proc::inotify::IN_ISDIR
        } else {
            0
        };
        crate::proc::inotify::notify(
            self.key(),
            crate::proc::inotify::IN_MOVED_FROM | directory_flag,
            cookie,
            Some(source_name),
        );
        crate::proc::inotify::notify(
            target_directory.key(),
            crate::proc::inotify::IN_MOVED_TO | directory_flag,
            cookie,
            Some(target_name),
        );
        crate::proc::inotify::notify(
            source.key(),
            crate::proc::inotify::IN_MOVE_SELF | directory_flag,
            cookie,
            None,
        );

        if let Some(replaced) = replaced {
            replaced.notify_unlinked(replaced.inotify_mask(0));
        }

        Ok(())
    }

    /// Signals a link-count change or the removal of the last pathname.
    fn notify_unlinked(&self, directory_flag: u32) {
        let mask = if self.getattr().is_ok_and(|attrs| attrs.links != 0) {
            crate::proc::inotify::IN_ATTRIB
        } else {
            crate::proc::inotify::IN_DELETE_SELF
        };
        crate::proc::inotify::notify(self.key(), mask | directory_flag, 0, None);
    }

    /// Reads executable bytes and records successful data access.
    pub(crate) fn read_executable(&self) -> Result<(VnodeAttr, Vec<u8>)> {
        let snapshot = self.inner.operations.read_executable(self)?;

        if !snapshot.1.is_empty() {
            crate::proc::inotify::notify(
                self.key(),
                self.inotify_mask(crate::proc::inotify::IN_ACCESS),
                0,
                None,
            );
        }

        Ok(snapshot)
    }

    /// Retains backend state for a shared writable mapping.
    pub(crate) fn begin_shared_write(&self) -> Result<Option<Arc<()>>> {
        self.inner.operations.begin_shared_write()
    }

    /// Reads bytes at an explicit offset.
    pub fn read_at(&self, offset: u64, sink: &mut IoSink<'_>) -> Result<usize> {
        let read = self.inner.operations.read_at(self, offset, sink)?;

        if read != 0 {
            crate::proc::inotify::notify(
                self.key(),
                self.inotify_mask(crate::proc::inotify::IN_ACCESS),
                0,
                None,
            );
        }

        Ok(read)
    }

    /// Reads with an open context and notifies inode watchers after a nonempty transfer.
    pub(crate) fn read_at_with_flags(
        &self,
        file_context: usize,
        offset: u64,
        sink: &mut IoSink<'_>,
        flags: u32,
    ) -> Result<usize> {
        let read =
            self.inner
                .operations
                .read_at_with_flags(self, file_context, offset, sink, flags)?;
        if read != 0 {
            crate::proc::inotify::notify(
                self.key(),
                self.inotify_mask(crate::proc::inotify::IN_ACCESS),
                0,
                None,
            );
        }

        Ok(read)
    }

    /// Writes bytes at an explicit offset.
    pub fn write_at(&self, offset: u64, source: &IoSource<'_>) -> Result<usize> {
        let written = self.inner.operations.write_at(self, offset, source)?;

        if written != 0 {
            crate::proc::inotify::notify(
                self.key(),
                self.inotify_mask(crate::proc::inotify::IN_MODIFY),
                0,
                None,
            );
        }

        Ok(written)
    }

    /// Writes with an open context and notifies inode watchers after a nonempty transfer.
    pub(crate) fn write_at_with_flags(
        &self,
        file_context: usize,
        offset: u64,
        source: &IoSource<'_>,
        flags: u32,
    ) -> Result<usize> {
        let written =
            self.inner
                .operations
                .write_at_with_flags(self, file_context, offset, source, flags)?;
        if written != 0 {
            crate::proc::inotify::notify(
                self.key(),
                self.inotify_mask(crate::proc::inotify::IN_MODIFY),
                0,
                None,
            );
        }

        Ok(written)
    }

    /// Queries readiness using the open context, cursor, and status flags.
    pub(crate) fn poll_with_flags(
        &self,
        file_context: usize,
        offset: u64,
        events: PollEvents,
        flags: u32,
    ) -> Result<PollEvents> {
        self.inner
            .operations
            .poll(self, file_context, offset, events, flags)
    }

    /// Collects backend wake sources for the open context.
    pub(crate) fn poll_events<'a>(
        &'a self,
        file_context: usize,
        events: PollEvents,
        output: &mut Vec<EventSource<'a>>,
    ) -> bool {
        self.inner
            .operations
            .poll_events(self, file_context, events, output)
    }

    /// Returns the terminal state exposed by the backend, when available.
    pub(crate) fn terminal_state(&self) -> Option<TerminalState> {
        self.inner.operations.terminal_state(self)
    }

    /// Atomically appends bytes.
    pub fn append(&self, source: &IoSource<'_>) -> Result<(usize, u64)> {
        let result = self.inner.operations.append(self, source)?;

        if result.0 != 0 {
            crate::proc::inotify::notify(
                self.key(),
                self.inotify_mask(crate::proc::inotify::IN_MODIFY),
                0,
                None,
            );
        }

        Ok(result)
    }

    /// Changes file size.
    pub fn truncate(&self, size: u64) -> Result<()> {
        self.inner.operations.truncate(self, size)?;
        crate::proc::inotify::notify(
            self.key(),
            self.inotify_mask(crate::proc::inotify::IN_MODIFY),
            0,
            None,
        );

        Ok(())
    }

    /// Returns this vnode's unified page-cache object.
    fn memory_object(&self) -> Result<Arc<VmObject>> {
        let object = self.inner.operations.memory_object(self)?;

        if object.kind() != ObjectKind::Vnode {
            return Err(Error::Io);
        }

        Ok(object)
    }

    /// Resolves backing storage for one open file's mapping request.
    pub fn mapping_object(
        &self,
        file_context: usize,
        offset: u64,
        length: u64,
    ) -> Result<(Arc<VmObject>, u64)> {
        self.inner
            .operations
            .mapping_object(self, file_context, offset, length)
    }

    /// Returns a kernel-owned link's anchor without acquiring another open description.
    pub(super) fn path_link(&self) -> Result<Option<super::vfs::PathAnchor>> {
        self.inner.operations.path_link(self)
    }

    /// Reads a symbolic-link target.
    pub fn readlink(&self) -> Result<Box<[u8]>> {
        let target = self.inner.operations.readlink(self)?;
        crate::proc::inotify::notify(
            self.key(),
            self.inotify_mask(crate::proc::inotify::IN_ACCESS),
            0,
            None,
        );

        Ok(target)
    }

    /// Reads a batch of directory entries.
    pub fn readdir(&self, cursor: u64, maximum: usize) -> Result<(Vec<DirEntry>, u64)> {
        let entries = self.inner.operations.readdir(self, cursor, maximum)?;
        crate::proc::inotify::notify(
            self.key(),
            self.inotify_mask(crate::proc::inotify::IN_ACCESS),
            0,
            None,
        );

        Ok(entries)
    }

    /// Flushes vnode state.
    pub fn fsync(&self) -> Result<()> {
        self.inner.operations.fsync(self)
    }

    /// Performs a control operation.
    pub fn ioctl(
        &self,
        file_context: usize,
        context: IoctlContext,
        request: u64,
        value: u64,
        argument: &mut [u8],
    ) -> Result<u64> {
        self.inner
            .operations
            .ioctl(self, file_context, context, request, value, argument)
    }

    /// Calls the backend to acquire an open context.
    pub(crate) fn open(&self, flags: u32) -> Result<usize> {
        let context = self.inner.operations.open(self, flags)?;
        crate::proc::inotify::notify(
            self.key(),
            self.inotify_mask(crate::proc::inotify::IN_OPEN),
            0,
            None,
        );

        Ok(context)
    }

    /// Releases a backend open context after its final reference closes.
    pub(crate) fn close(&self, file_context: usize, flags: u32) {
        self.inner.operations.close(self, file_context, flags);
        let mask = if flags & super::file::OpenFlags::WRITE.bits() != 0 {
            crate::proc::inotify::IN_CLOSE_WRITE
        } else {
            crate::proc::inotify::IN_CLOSE_NOWRITE
        };
        crate::proc::inotify::notify(self.key(), self.inotify_mask(mask), 0, None);
    }

    /// Downcasts filesystem-private vnode operations.
    pub(super) fn operations_as<T: Any>(&self) -> Option<&T> {
        self.inner.operations.as_any().downcast_ref::<T>()
    }
}

impl fmt::Debug for Vnode {
    /// Formats the stable identity and kind without invoking backend operations.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Vnode")
            .field("key", &self.key())
            .field("kind", &self.kind())
            .finish_non_exhaustive()
    }
}

impl PartialEq for Vnode {
    /// Compares vnode identities without calling either filesystem.
    fn eq(&self, other: &Self) -> bool {
        self.key() == other.key()
    }
}

impl Eq for Vnode {}

/// Active vnode identity index. Weak entries never pin a filesystem tree.
pub(super) struct VnodeCache(super::cache::IdentityCache<VnodeInner>);

impl VnodeCache {
    /// Creates an empty weak identity index for active vnodes.
    pub const fn new() -> Self {
        Self(super::cache::IdentityCache::new())
    }

    /// Reuses the active vnode for an identity or builds a candidate outside the cache lock.
    pub fn get_or_create(&self, key: u64, create: impl FnOnce() -> Result<Vnode>) -> Result<Vnode> {
        self.0
            .get_or_create(key, || Ok(create()?.inner))
            .map(|inner| Vnode { inner })
    }
}

/// Non-owning vnode reference used for parent links.
#[derive(Clone, Default)]
pub struct VnodeWeak {
    inner: Weak<VnodeInner>,
}

impl VnodeWeak {
    /// Creates an empty weak vnode reference.
    pub fn new() -> Self {
        Self::default()
    }

    /// Upgrades the reference while the vnode remains active.
    pub fn upgrade(&self) -> Option<Vnode> {
        self.inner.upgrade().map(|inner| Vnode { inner })
    }
}
