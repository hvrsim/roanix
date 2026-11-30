//! Ext4 VFS adapter.
//!
//! The ext4 core owns allocation, checksums, and journal transactions. One
//! sleepable mutex serializes core operations per volume. Inode numbers are
//! stable across rename. The last live vnode reaps a zero-link inode.

use alloc::{
    boxed::Box,
    collections::BTreeMap,
    sync::{Arc, Weak},
    vec::Vec,
};
use core::{
    any::Any,
    sync::atomic::{AtomicBool, Ordering},
};

use rsext4::{
    BlockIo, Clock, DeviceCapabilities, DeviceGeometry, DirectoryCursor, DirectoryEntryType,
    Ext4Error, Ext4ErrorKind, Ext4Result, Ext4Timestamp, FileName, FilePermissions, InodeInfo,
    InodeMetadataUpdate, InodeNumber, MountOptions, MountServices, MountedServices,
    MutationContext, NoopObserver, RenameOptions, SectorId, UnlinkOutcome,
};

use crate::{
    device::block::{BlockClaim, BlockDevice},
    mem::{IoSink, IoSource, VmObject},
    sys::{
        clock,
        sync::{Mutex, Once},
    },
};

use super::{
    Error, Result,
    io::{MappedFile, MappedPager, staged_read, staged_write, zeroed},
    vnode::{
        CreateKind, DirEntry, FileSystem, FilesystemId, NodeId, Permissions, SetAttr, StatFs,
        Vnode, VnodeAttr, VnodeCache, VnodeKey, VnodeKind, VnodeOps,
    },
};

/// Sector adapter backed by the mount's read or write claim.
struct Disk(BlockClaim);

impl BlockIo for Disk {
    /// Writes exact sectors through the mount's claim.
    fn write(&mut self, bytes: &[u8], sector: SectorId, count: u32) -> Ext4Result<()> {
        self.0
            .write_blocks(sector.raw(), count, bytes)
            .map_err(|failure| match failure {
                crate::device::Error::ReadOnly => Ext4Error::read_only(),
                _ => Ext4Error::io(),
            })
    }

    /// Reads exact sectors through the block layer.
    fn read(&mut self, bytes: &mut [u8], sector: SectorId, count: u32) -> Ext4Result<()> {
        self.0
            .device()
            .read_blocks(sector.raw(), count, bytes)
            .map_err(|_| Ext4Error::io())
    }

    /// Supplies hardware sector geometry for journal and filesystem I/O.
    fn geometry(&self) -> DeviceGeometry {
        let disk = self.0.device();
        DeviceGeometry::new(disk.logical_block_size(), disk.block_count())
    }

    /// Advertises only the durability operations supported by this adapter.
    fn capabilities(&self) -> DeviceCapabilities {
        DeviceCapabilities {
            flush: self.0.device().supports_flush(),
            ..DeviceCapabilities::default()
        }
    }

    /// Waits for pending device writes to become durable.
    fn flush(&mut self) -> Ext4Result<()> {
        self.0.device().flush().map_err(|_| Ext4Error::io())
    }
}

/// Realtime source for on-disk ext4 timestamps.
struct WallClock;

impl Clock for WallClock {
    /// Returns the kernel realtime clock in ext4's seconds and nanoseconds representation.
    fn now(&self) -> Ext4Result<Ext4Timestamp> {
        Ok(timestamp(
            i64::try_from(clock::realtime_ns()).unwrap_or(i64::MAX),
        ))
    }
}

/// Serialized ext4 filesystem and its injected runtime services.
type Core = rsext4::Ext4<Disk, MountedServices<(), NoopObserver>>;

/// One ext4 mount and its I/O mode.
pub(super) struct Ext4 {
    id: FilesystemId,
    read_only: bool,
    core: Mutex<Core>,
    root: Once<Vnode>,
    nodes: VnodeCache,
}

/// One stable ext4 inode, including a zero-link inode held open by clients.
struct Node {
    filesystem: Weak<Ext4>,
    number: InodeNumber,
    orphan: AtomicBool,
    mapping: MappedFile,
    cookies: Mutex<Cookies>,
}

/// Converts indexed directory hash positions into stable VFS cookies.
#[derive(Default)]
struct Cookies {
    uids: BTreeMap<(u32, u32, u32), u64>,
    indexed: Vec<DirectoryCursor>,
}

/// Bit separating indexed cookies from linear offsets in a signed file offset.
const INDEXED_COOKIE: u64 = 1 << 62;

/// Exhausted directory position representable by the seek ABI.
const END_COOKIE: u64 = i64::MAX as u64;

impl Cookies {
    /// Recovers the backend position named by a previously issued cookie.
    fn decode(&self, cookie: u64) -> Result<DirectoryCursor> {
        match cookie {
            0 => Ok(DirectoryCursor::Start),
            END_COOKIE => Ok(DirectoryCursor::End),
            number if number & INDEXED_COOKIE != 0 => self
                .indexed
                .get((number & !INDEXED_COOKIE) as usize)
                .copied()
                .ok_or(Error::InvalidArgument),
            number => Ok(DirectoryCursor::Linear { offset: number - 1 }),
        }
    }

    /// Publishes a resumable position without discarding hash collision information.
    fn encode(&mut self, cursor: DirectoryCursor) -> Result<u64> {
        match cursor {
            DirectoryCursor::Start => Ok(0),
            DirectoryCursor::End => Ok(END_COOKIE),
            DirectoryCursor::Linear { offset } => offset
                .checked_add(1)
                .filter(|end| *end < INDEXED_COOKIE)
                .ok_or(Error::FileTooLarge),
            DirectoryCursor::HTree {
                major,
                minor,
                collision,
            } => {
                let key = (major, minor, collision);
                if let Some(cookie) = self.uids.get(&key) {
                    return Ok(*cookie);
                }

                self.indexed
                    .try_reserve(1)
                    .map_err(|_| Error::OutOfMemory)?;
                let cookie = INDEXED_COOKIE | self.indexed.len() as u64;
                self.indexed.push(cursor);
                self.uids.insert(key, cookie);
                Ok(cookie)
            }
        }
    }
}

impl Ext4 {
    /// Claims the volume and opens its root. Read-only mounts skip journal replay.
    pub(super) fn new(device: Arc<BlockDevice>, read_only: bool) -> Result<Arc<Self>> {
        let (claim, options) = if read_only {
            (device.claim(), MountOptions::read_only_no_journal_replay())
        } else {
            (device.claim_writable(), MountOptions::read_write())
        };
        let services = MountServices::new(WallClock, (), NoopObserver);
        let mut core =
            Core::mount(Disk(claim.map_err(Error::from)?), services, options).map_err(error)?;
        let root_number = core.root_inode();
        let info = core.inode(root_number).map_err(error)?;
        let filesystem = Arc::new(Self {
            id: FilesystemId::allocate(),
            read_only,
            core: Mutex::new(core),
            root: Once::new(),
            nodes: VnodeCache::new(),
        });
        let root = filesystem.node(info)?;
        filesystem.root.call_once(|| root);
        Ok(filesystem)
    }

    /// Gets or creates the unique live vnode for an allocated inode.
    fn node(self: &Arc<Self>, info: InodeInfo) -> Result<Vnode> {
        let number = info.number;
        let kind = vnode_kind(info.file_type())?;
        self.nodes.get_or_create(number.as_u64(), || {
            Ok(Vnode::new(
                self.key(number),
                kind,
                Box::new(Node {
                    filesystem: Arc::downgrade(self),
                    number,
                    orphan: AtomicBool::new(false),
                    mapping: MappedFile::new(),
                    cookies: Mutex::new(Cookies::default()),
                }),
            ))
        })
    }

    /// Builds the VFS identity of an ext4 inode.
    fn key(&self, number: InodeNumber) -> VnodeKey {
        VnodeKey {
            filesystem: self.id,
            node: NodeId::new(number.as_u64()),
        }
    }
}

impl FileSystem for Ext4 {
    /// Returns the unique identity of this mount's inode space.
    fn id(&self) -> FilesystemId {
        self.id
    }

    /// Reports the native format name.
    fn name(&self) -> &str {
        "ext4"
    }

    /// Returns the mounted root vnode.
    fn root(&self) -> Vnode {
        self.root.get().expect("ext4 root initialized").clone()
    }

    /// Reports current allocation counters.
    fn statfs(&self) -> StatFs {
        let stats = self.core.lock().statfs();
        StatFs {
            filesystem_type: 0xef53,
            block_size: stats.block_size,
            total_bytes: stats.total_blocks.saturating_mul(stats.block_size),
            used_bytes: stats
                .total_blocks
                .saturating_sub(stats.free_blocks)
                .saturating_mul(stats.block_size),
            total_nodes: u64::from(stats.total_inodes),
            used_nodes: u64::from(stats.total_inodes.saturating_sub(stats.free_inodes)),
        }
    }

    fn read_only(&self) -> bool {
        self.read_only
    }

    /// Commits pending transactions and flushes the device.
    fn sync(&self) -> Result<()> {
        if self.read_only {
            return Ok(());
        }
        self.core.lock().sync().map_err(error)
    }
}

impl Drop for Ext4 {
    /// Finalizes the mount before releasing its device claim.
    fn drop(&mut self) {
        if let Err(failure) = self.core.get_mut().unmount() {
            log::error!("ext4 unmount: {failure}");
        }
    }
}

impl Node {
    /// Pins the volume around an inode operation.
    fn filesystem(&self) -> Result<Arc<Ext4>> {
        self.filesystem.upgrade().ok_or(Error::Io)
    }

    fn writable_filesystem(&self) -> Result<Arc<Ext4>> {
        let filesystem = self.filesystem()?;
        if filesystem.read_only() {
            return Err(Error::ReadOnly);
        }
        Ok(filesystem)
    }

    /// Converts core inode metadata to the VFS representation.
    fn attributes(&self, key: VnodeKey, kind: VnodeKind, info: InodeInfo) -> VnodeAttr {
        VnodeAttr {
            key,
            kind,
            uid: info.uid,
            gid: info.gid,
            size: info.size,
            links: u64::from(info.links),
            mode: info.mode & 0o7777,
            accessed_ns: i64::from(info.atime as i32) * 1_000_000_000,
            modified_ns: i64::from(info.mtime as i32) * 1_000_000_000,
            changed_ns: i64::from(info.ctime as i32) * 1_000_000_000,
        }
    }

    /// Handles zero-link publication while the VFS still pins the destination vnode.
    fn mark_orphan(vnode: &Vnode, outcome: UnlinkOutcome) {
        if outcome.requires_reap() {
            let node = vnode
                .operations_as::<Self>()
                .expect("ext4 orphan backend identity");
            debug_assert_eq!(node.number, outcome.inode);
            node.orphan.store(true, Ordering::Release);
        }
    }

    /// Clears privilege bits before changing a file's contents.
    fn clear_set_id(&self, core: &mut Core, info: InodeInfo) -> Result<()> {
        if info.mode & 0o6000 != 0 {
            let mode = FilePermissions::new(info.mode & 0o1777).map_err(error)?;
            core.update_inode_metadata(
                self.number,
                InodeMetadataUpdate {
                    permissions: Some(mode),
                    ..Default::default()
                },
            )
            .map_err(error)?;
        }

        Ok(())
    }

    /// Serializes the transfer and append offset without faulting user pages
    /// under the filesystem lock.
    fn write(&self, offset: Option<u64>, source: &IoSource<'_>) -> Result<(usize, u64)> {
        let filesystem = self.writable_filesystem()?;
        let _writer = self.mapping.transfer.write();
        let info = filesystem.core.lock().inode(self.number).map_err(error)?;

        if info.file_type() != DirectoryEntryType::RegularFile {
            return Err(Error::Unsupported);
        }

        let offset = offset.unwrap_or(info.size);
        offset
            .checked_add(source.len() as u64)
            .ok_or(Error::FileTooLarge)?;

        let mut length = info.size;
        let count = staged_write(source, |done, bytes| {
            let mut core = filesystem.core.lock();
            if done == 0 {
                self.clear_set_id(&mut core, info)?;
            }

            let start = offset + done as u64;
            let end = start + bytes.len() as u64;
            let written = core.write_inode(self.number, start, bytes).map_err(error);
            length = if written.is_ok() {
                length.max(end)
            } else {
                core.inode(self.number).map_or(length, |inode| inode.size)
            };

            self.mapping.refresh(start, end, length);
            written.map(|()| bytes.len())
        })?;

        Ok((count, offset + count as u64))
    }
}

impl Drop for Node {
    /// Returns the orphan's blocks and inode after the last vnode reference expires.
    fn drop(&mut self) {
        if *self.orphan.get_mut()
            && let Some(filesystem) = self.filesystem.upgrade()
            && let Err(failure) = filesystem.core.lock().reap_unlinked_inode(self.number)
        {
            log::error!(
                "ext4 could not reclaim inode {}: {failure}",
                self.number.raw()
            );
        }
    }
}

impl VnodeOps for Node {
    /// Supports checked downcasts within this adapter.
    fn as_any(&self) -> &dyn Any {
        self
    }

    /// Reads the latest inode attributes under the volume lock.
    fn getattr(&self, vnode: &Vnode) -> Result<VnodeAttr> {
        let info = self
            .filesystem()?
            .core
            .lock()
            .inode(self.number)
            .map_err(error)?;
        Ok(self.attributes(vnode.key(), vnode.kind(), info))
    }

    /// Updates length, ownership, permissions, or timestamps.
    fn setattr(&self, vnode: &Vnode, attr: SetAttr) -> Result<()> {
        let filesystem = self.writable_filesystem()?;
        let _writer = self.mapping.transfer.write();
        let mut core = filesystem.core.lock();
        let info = core.inode(self.number).map_err(error)?;
        let owner = (attr.uid.is_some() || attr.gid.is_some())
            .then_some((attr.uid.unwrap_or(info.uid), attr.gid.unwrap_or(info.gid)));
        let permissions = attr
            .mode
            .map(FilePermissions::new)
            .transpose()
            .map_err(error)?;

        if let Some(size) = attr.size {
            if vnode.kind() != VnodeKind::Regular {
                return Err(Error::InvalidArgument);
            }
            self.clear_set_id(&mut core, info)?;
            let result = core.truncate_inode(self.number, size).map_err(error);
            let length = if result.is_ok() {
                size
            } else {
                core.inode(self.number)
                    .map_or(info.size, |inode| inode.size)
            };

            self.mapping
                .refresh(size.min(info.size), size.max(info.size), length);
            result?;
        }

        if owner.is_some()
            || permissions.is_some()
            || attr.accessed_ns.is_some()
            || attr.modified_ns.is_some()
        {
            core.update_inode_metadata(
                self.number,
                InodeMetadataUpdate {
                    owner,
                    permissions,
                    atime: attr.accessed_ns.map(timestamp),
                    mtime: attr.modified_ns.map(timestamp),
                    ..Default::default()
                },
            )
            .map_err(error)?;
        }
        Ok(())
    }

    /// Resolves a byte name below the current inode.
    fn lookup(&self, _directory: &Vnode, name: &[u8]) -> Result<Vnode> {
        let filesystem = self.filesystem()?;
        let name = FileName::new(name).map_err(error)?;
        let info = filesystem
            .core
            .lock()
            .lookup_child(self.number, name)
            .map_err(error)?
            .ok_or(Error::NotFound)?;
        filesystem.node(info)
    }

    /// Resolves the current parent, including after a cross-directory rename.
    fn parent(&self, directory: &Vnode) -> Result<Vnode> {
        self.lookup(directory, b"..")
    }

    /// Creates a regular file, directory, or symbolic link.
    fn create(
        &self,
        _directory: &Vnode,
        name: &[u8],
        kind: CreateKind,
        permissions: Permissions,
    ) -> Result<Vnode> {
        let filesystem = self.writable_filesystem()?;
        let name = FileName::new(name).map_err(error)?;
        let owner = MutationContext::new(permissions.uid, permissions.gid, 0, 0);
        let mode = FilePermissions::new(permissions.mode).map_err(error)?;
        let mut core = filesystem.core.lock();
        let info = match kind {
            CreateKind::Regular => core.create_regular_file(owner, self.number, name, mode),
            CreateKind::Directory => core.create_directory(owner, self.number, name, mode),
            CreateKind::Symlink(target) => core.create_symlink(owner, self.number, name, &target),
            CreateKind::Socket | CreateKind::Fifo => return Err(Error::Unsupported),
        }
        .map_err(error)?;
        drop(core);
        filesystem.node(info)
    }

    /// Adds a name for an allocated non-directory inode.
    fn link(&self, directory: &Vnode, name: &[u8], target: &Vnode) -> Result<()> {
        if directory.key().filesystem != target.key().filesystem {
            return Err(Error::CrossDevice);
        }
        let target = target.operations_as::<Self>().ok_or(Error::CrossDevice)?;
        let name = FileName::new(name).map_err(error)?;
        self.writable_filesystem()?
            .core
            .lock()
            .hard_link(target.number, self.number, name)
            .map_err(error)?;
        Ok(())
    }

    /// Unlinks a name and delays orphan cleanup until its live vnode goes away.
    fn unlink(&self, directory: &Vnode, name: &[u8], remove_directory: bool) -> Result<()> {
        let filesystem = self.writable_filesystem()?;
        let target = self.lookup(directory, name)?;
        let name = FileName::new(name).map_err(error)?;
        let mut core = filesystem.core.lock();
        let outcome = if remove_directory {
            core.remove_empty_directory(self.number, name)
        } else {
            core.unlink(self.number, name)
        }
        .map_err(error)?;

        Self::mark_orphan(&target, outcome);
        Ok(())
    }

    /// Renames a directory entry and preserves an open destination if replaced.
    fn rename(
        &self,
        source: &Vnode,
        source_name: &[u8],
        destination: &Vnode,
        name: &[u8],
    ) -> Result<()> {
        if source.key().filesystem != destination.key().filesystem {
            return Err(Error::CrossDevice);
        }
        let filesystem = self.writable_filesystem()?;

        let directory = destination
            .operations_as::<Self>()
            .ok_or(Error::CrossDevice)?;
        let target = match directory.lookup(destination, name) {
            Ok(target) => Some(target),
            Err(Error::NotFound) => None,
            Err(failure) => return Err(failure),
        };
        let source_name = FileName::new(source_name).map_err(error)?;
        let name = FileName::new(name).map_err(error)?;
        let mut core = filesystem.core.lock();
        let outcome = core
            .rename(
                self.number,
                source_name,
                directory.number,
                name,
                RenameOptions::default(),
            )
            .map_err(error)?;

        if let Some(replaced) = outcome.replaced {
            let target = target.as_ref().ok_or(Error::Io)?;
            Self::mark_orphan(target, replaced);
        }

        Ok(())
    }

    /// Copies regular file bytes through the coherent core cache.
    fn read_at(&self, vnode: &Vnode, offset: u64, sink: &mut IoSink<'_>) -> Result<usize> {
        if vnode.kind() != VnodeKind::Regular {
            return Err(if vnode.kind() == VnodeKind::Directory {
                Error::IsDirectory
            } else {
                Error::Unsupported
            });
        }
        let filesystem = self.filesystem()?;
        let _reader = self.mapping.transfer.read();
        staged_read(sink, |done, bytes| {
            let position = offset.checked_add(done as u64).ok_or(Error::FileTooLarge)?;
            filesystem
                .core
                .lock()
                .read_inode(self.number, position, bytes)
                .map_err(error)
        })
    }

    /// Retains the inode and mount for private and shared read-only mappings.
    fn mapping_object(
        &self,
        vnode: &Vnode,
        _context: usize,
        offset: u64,
        length: u64,
    ) -> Result<(Arc<VmObject>, u64)> {
        if vnode.kind() != VnodeKind::Regular {
            return Err(Error::Unsupported);
        }

        let filesystem = self.filesystem()?;
        let mut core = filesystem.core.lock();
        let size = core.inode(self.number).map_err(error)?.size;
        let number = self.number;

        self.mapping.mapping(
            size,
            offset,
            length,
            MappedPager {
                vnode: vnode.clone(),
                filesystem: filesystem.clone(),
                read: move |_: &Vnode, filesystem: &Ext4, position, bytes: &mut [u8]| {
                    filesystem
                        .core
                        .lock()
                        .read_inode(number, position, bytes)
                        .map_err(error)
                },
            },
        )
    }

    /// Writes regular file data at the supplied offset.
    fn write_at(&self, _vnode: &Vnode, offset: u64, source: &IoSource<'_>) -> Result<usize> {
        self.write(Some(offset), source).map(|(written, _)| written)
    }

    /// Writes at the current end while excluding concurrent writes and truncations.
    fn append(&self, _vnode: &Vnode, source: &IoSource<'_>) -> Result<(usize, u64)> {
        self.write(None, source)
    }

    /// Sets a regular file's logical length.
    fn truncate(&self, vnode: &Vnode, size: u64) -> Result<()> {
        self.setattr(
            vnode,
            SetAttr {
                size: Some(size),
                ..Default::default()
            },
        )
    }

    /// Snapshots both metadata and bytes under one lock for executable loading.
    fn read_executable(&self, vnode: &Vnode) -> Result<(VnodeAttr, Vec<u8>)> {
        let filesystem = self.filesystem()?;
        let mut core = filesystem.core.lock();
        let info = core.inode(self.number).map_err(error)?;
        let mut bytes = zeroed(usize::try_from(info.size).map_err(|_| Error::FileTooLarge)?)?;
        if core.read_inode(self.number, 0, &mut bytes).map_err(error)? != bytes.len() {
            return Err(Error::Io);
        }

        Ok((self.attributes(vnode.key(), vnode.kind(), info), bytes))
    }

    /// Returns the stored byte target of a symbolic link.
    fn readlink(&self, vnode: &Vnode) -> Result<Box<[u8]>> {
        if vnode.kind() != VnodeKind::Symlink {
            return Err(Error::InvalidArgument);
        }
        let filesystem = self.filesystem()?;
        let mut core = filesystem.core.lock();
        let info = core.inode(self.number).map_err(error)?;
        if info.size > super::path::MAX_PATH_LEN as u64 {
            return Err(Error::NameTooLong);
        }

        let mut bytes = zeroed(info.size as usize)?;
        if core.read_inode(self.number, 0, &mut bytes).map_err(error)? != bytes.len() {
            return Err(Error::Io);
        }
        Ok(bytes.into_boxed_slice())
    }

    /// Enumerates the inode's directory with linear or indexed cookies.
    fn readdir(
        &self,
        _directory: &Vnode,
        cookie: u64,
        maximum: usize,
    ) -> Result<(Vec<DirEntry>, u64)> {
        let filesystem = self.filesystem()?;
        let mut core = filesystem.core.lock();
        let mut cookies = self.cookies.lock();
        let cursor = cookies.decode(cookie)?;
        let entries = core
            .read_directory(self.number, cursor, maximum)
            .map_err(error)?;
        let mut output = Vec::new();
        output
            .try_reserve_exact(entries.len())
            .map_err(|_| Error::OutOfMemory)?;
        let mut next = cookie;

        for entry in entries {
            let kind = match entry.file_type {
                DirectoryEntryType::Unknown => {
                    vnode_kind(core.inode(entry.inode).map_err(error)?.file_type())?
                }
                kind => vnode_kind(kind)?,
            };
            next = cookies.encode(entry.next_cursor)?;
            output.push(DirEntry {
                name: entry.name.into(),
                key: filesystem.key(entry.inode),
                kind,
                offset: next,
            });
        }
        Ok((output, next))
    }

    /// Commits this inode's pending writes through the volume journal.
    fn fsync(&self, _vnode: &Vnode) -> Result<()> {
        self.filesystem()?.sync()
    }
}

/// Converts nanoseconds since the epoch to an ext4 timestamp.
fn timestamp(ns: i64) -> Ext4Timestamp {
    Ext4Timestamp::new(
        ns.div_euclid(1_000_000_000),
        ns.rem_euclid(1_000_000_000) as u32,
    )
}

/// Maps the native directory entry kinds into VFS kinds.
fn vnode_kind(kind: DirectoryEntryType) -> Result<VnodeKind> {
    Ok(match kind {
        DirectoryEntryType::RegularFile => VnodeKind::Regular,
        DirectoryEntryType::Directory => VnodeKind::Directory,
        DirectoryEntryType::CharacterDevice => VnodeKind::CharacterDevice,
        DirectoryEntryType::BlockDevice => VnodeKind::BlockDevice,
        DirectoryEntryType::Fifo => VnodeKind::Fifo,
        DirectoryEntryType::Socket => VnodeKind::Socket,
        DirectoryEntryType::Symlink => VnodeKind::Symlink,
        DirectoryEntryType::Unknown => return Err(Error::Io),
    })
}

/// Preserves filesystem failures when crossing the ext4 core boundary.
fn error(failure: Ext4Error) -> Error {
    match failure.kind() {
        Ext4ErrorKind::NotFound => Error::NotFound,
        Ext4ErrorKind::AlreadyExists => Error::AlreadyExists,
        Ext4ErrorKind::NotDirectory => Error::NotDirectory,
        Ext4ErrorKind::IsDirectory => Error::IsDirectory,
        Ext4ErrorKind::NotEmpty => Error::NotEmpty,
        Ext4ErrorKind::Busy => Error::Busy,
        Ext4ErrorKind::ReadOnly => Error::ReadOnly,
        Ext4ErrorKind::NoSpace | Ext4ErrorKind::QuotaExceeded | Ext4ErrorKind::TooManyLinks => {
            Error::NoSpace
        }
        Ext4ErrorKind::NoMemory => Error::OutOfMemory,
        Ext4ErrorKind::PermissionDenied => Error::PermissionDenied,
        Ext4ErrorKind::InvalidMagic
        | Ext4ErrorKind::BadSuperblock
        | Ext4ErrorKind::InvalidInput => Error::InvalidArgument,
        Ext4ErrorKind::FileTooLarge | Ext4ErrorKind::Overflow => Error::FileTooLarge,
        Ext4ErrorKind::Unsupported
        | Ext4ErrorKind::UnsupportedFeature
        | Ext4ErrorKind::UnsupportedCapability => Error::Unsupported,
        _ => Error::Io,
    }
}
