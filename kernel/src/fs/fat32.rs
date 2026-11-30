//! FAT32 VFS adapter.
//!
//! The FAT core manages allocation, FAT mirroring and long names. Each
//! volume has a sleepable lock covering its storage cursor and live vnode
//! identities. Vnodes use mount-local identities that survive rename.

use alloc::{
    boxed::Box,
    collections::BTreeMap,
    format,
    string::String,
    sync::{Arc, Weak},
    vec::Vec,
};
use core::{
    any::Any,
    str,
    sync::atomic::{AtomicBool, Ordering},
};

use fatfs::{Date, DateTime, IoBase, Read, Seek, SeekFrom, Time, TimeProvider, Write};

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

/// Mount-local number assigned to the FAT32 root directory.
const ROOT: u64 = 1;

/// Byte-oriented disk I/O and position used by the FAT implementation.
struct Disk {
    storage: Arc<VolumeStorage>,
    position: u64,
    cached_sector: Option<u64>,
    sector: Vec<u8>,
}

struct VolumeStorage {
    claim: BlockClaim,
    /// fatfs can cache a corrected FSInfo sector even on a read-only mount.
    /// Discard this advisory update during teardown of that mount.
    discard_unmount_writes: AtomicBool,
}

impl fatfs::IoError for Error {
    /// Reports whether a failed transfer can be retried immediately.
    fn is_interrupted(&self) -> bool {
        *self == Self::Interrupted
    }

    /// Reports a short metadata read as an I/O failure.
    fn new_unexpected_eof_error() -> Self {
        Self::Io
    }

    /// Reports a write that made no progress as an I/O failure.
    fn new_write_zero_error() -> Self {
        Self::Io
    }
}

impl IoBase for Disk {
    type Error = Error;
}

impl Read for Disk {
    /// Reads bytes at the core's current position.
    fn read(&mut self, bytes: &mut [u8]) -> Result<usize> {
        let device = self.storage.claim.device();
        if bytes.is_empty() || self.position == device.size_bytes() {
            return Ok(0);
        }

        let sector_size = self.sector.len() as u64;
        let leading = (self.position % sector_size) as usize;
        let read = if leading == 0 && bytes.len() >= self.sector.len() {
            device
                .read_bytes(self.position, bytes)
                .map_err(Error::from)?
        } else {
            // FAT allocation scans read consecutive small entries from the same sector.
            let sector = self.position / sector_size;
            if self.cached_sector != Some(sector) {
                self.cached_sector = None;
                device
                    .read_blocks(sector, 1, &mut self.sector)
                    .map_err(Error::from)?;
                self.cached_sector = Some(sector);
            }
            let count = bytes.len().min(self.sector.len() - leading);
            bytes[..count].copy_from_slice(&self.sector[leading..leading + count]);
            count
        };
        self.position += read as u64;
        Ok(read)
    }
}

impl Write for Disk {
    /// Writes bytes under the exclusive range lease.
    fn write(&mut self, bytes: &[u8]) -> Result<usize> {
        self.cached_sector = None;
        let written = if self.storage.discard_unmount_writes.load(Ordering::Relaxed) {
            bytes.len()
        } else {
            self.storage
                .claim
                .write_bytes(self.position, bytes)
                .map_err(Error::from)?
        };
        self.position += written as u64;
        Ok(written)
    }

    /// Flushes pending writes to the device.
    fn flush(&mut self) -> Result<()> {
        if self.storage.claim.writable() {
            self.storage.claim.device().flush().map_err(Error::from)
        } else {
            Ok(())
        }
    }
}

impl Seek for Disk {
    /// Updates the disk byte position within the claimed device.
    fn seek(&mut self, origin: SeekFrom) -> Result<u64> {
        let size = self.storage.claim.device().size_bytes();
        let position = match origin {
            SeekFrom::Start(position) => Some(position),
            SeekFrom::Current(displacement) => self.position.checked_add_signed(displacement),
            SeekFrom::End(displacement) => size.checked_add_signed(displacement),
        }
        .filter(|position| *position <= size)
        .ok_or(Error::Io)?;

        self.position = position;
        Ok(position)
    }
}

/// FAT timestamps use kernel realtime interpreted as UTC.
#[derive(Debug)]
struct WallClock;

impl TimeProvider for WallClock {
    /// Returns the current day for FAT access timestamps.
    fn get_current_date(&self) -> Date {
        self.get_current_date_time().date
    }

    /// Returns the kernel time clamped to the DOS format's date range.
    fn get_current_date_time(&self) -> DateTime {
        timestamp(i64::try_from(clock::realtime_ns()).unwrap_or(i64::MAX))
    }
}

/// Mounted FAT core using the kernel block adapter.
type Core = fatfs::FileSystem<Disk, WallClock>;

/// A borrowed FAT directory stream which stays inside the volume lock.
type Directory<'volume> = fatfs::Dir<'volume, Disk, WallClock, fatfs::LossyOemCpConverter>;

/// A borrowed FAT file stream which stays inside the volume lock.
type File<'volume> = fatfs::File<'volume, Disk, WallClock, fatfs::LossyOemCpConverter>;

/// A borrowed FAT directory entry, including its canonical and short names.
type Entry<'volume> = fatfs::DirEntry<'volume, Disk, WallClock, fatfs::LossyOemCpConverter>;

/// One FAT32 mount and its weak active vnode cache.
pub(super) struct Fat32 {
    id: FilesystemId,
    state: Mutex<Volume>,
    root: Once<Vnode>,
    nodes: VnodeCache,
    storage: Arc<VolumeStorage>,
}

/// The disk filesystem and its mount-local mapping from names to identities.
struct Volume {
    core: Option<Core>,
    identities: Identities,
}

/// Stable identity for each recognized canonical name below a directory.
#[derive(Default)]
struct Identities {
    directories: BTreeMap<u64, BTreeMap<String, u64>>,
    last: u64,
}

impl Identities {
    /// Gets the identity of a record or assigns a fresh identity on first lookup.
    fn number(&mut self, parent: u64, name: &str) -> Result<u64> {
        let children = self.directories.entry(parent).or_default();

        if let Some(&number) = children.get(name) {
            return Ok(number);
        }

        self.last = self.last.checked_add(1).ok_or(Error::NoSpace)?;
        children.insert(String::from(name), self.last);
        Ok(self.last)
    }

    /// Removes a withdrawn directory entry and any empty child index.
    fn remove(&mut self, parent: u64, name: &str, number: u64) {
        if let Some(children) = self.directories.get_mut(&parent) {
            children.remove(name);
        }
        self.directories.remove(&number);
    }
}

/// An active FAT entry and its current name and parent.
struct Node {
    filesystem: Weak<Fat32>,
    number: u64,
    location: Mutex<Location>,
    mapping: MappedFile,
}

/// Namespace state of a vnode, serialized by the containing volume lock.
struct Location {
    parent: Option<Vnode>,
    name: String,
    removed: bool,
    opens: usize,
}

impl Fat32 {
    /// Claims and validates the FAT32 volume before publishing its root.
    pub(super) fn new(device: Arc<BlockDevice>, read_only: bool) -> Result<Arc<Self>> {
        let claim = if read_only {
            device.claim()
        } else {
            device.claim_writable()
        }
        .map_err(Error::from)?;
        validate_boot_sector(claim.device())?;
        let storage = Arc::new(VolumeStorage {
            claim,
            discard_unmount_writes: AtomicBool::new(false),
        });
        let core = Core::new(
            Disk {
                storage: storage.clone(),
                position: 0,
                cached_sector: None,
                sector: zeroed(device.logical_block_size() as usize)?,
            },
            fatfs::FsOptions::new().time_provider(WallClock),
        )
        .map_err(error)?;

        if core.fat_type() != fatfs::FatType::Fat32 {
            return Err(Error::Unsupported);
        }

        let filesystem = Arc::new(Self {
            id: FilesystemId::allocate(),
            state: Mutex::new(Volume {
                core: Some(core),
                identities: Identities {
                    directories: BTreeMap::new(),
                    last: ROOT,
                },
            }),
            root: Once::new(),
            nodes: VnodeCache::new(),
            storage,
        });
        let root = filesystem.node(ROOT, VnodeKind::Directory, None, String::new())?;
        filesystem.root.call_once(|| root);
        Ok(filesystem)
    }

    /// Returns the single active vnode for a mount-local identity.
    fn node(
        self: &Arc<Self>,
        number: u64,
        kind: VnodeKind,
        parent: Option<Vnode>,
        name: String,
    ) -> Result<Vnode> {
        self.nodes.get_or_create(number, || {
            Ok(Vnode::new(
                self.key(number),
                kind,
                Box::new(Node {
                    filesystem: Arc::downgrade(self),
                    number,
                    location: Mutex::new(Location {
                        parent,
                        name,
                        removed: false,
                        opens: 0,
                    }),
                    mapping: MappedFile::new(),
                }),
            ))
        })
    }

    /// Builds the VFS key for a registered FAT entry.
    fn key(&self, number: u64) -> VnodeKey {
        VnodeKey {
            filesystem: self.id,
            node: NodeId::new(number),
        }
    }
}

impl FileSystem for Fat32 {
    /// Returns the mount's filesystem identity.
    fn id(&self) -> FilesystemId {
        self.id
    }

    /// Returns the native FAT32 filesystem name.
    fn name(&self) -> &str {
        "fat32"
    }

    /// Pins the FAT root vnode.
    fn root(&self) -> Vnode {
        self.root.get().expect("fat32 root initialized").clone()
    }

    /// Reports cluster usage from the FAT.
    fn statfs(&self) -> StatFs {
        let volume = self.state.lock();
        let core = volume.core.as_ref().expect("live fat32 mount");
        let Ok(stats) = core.stats() else {
            return StatFs {
                filesystem_type: 0x4d44,
                block_size: u64::from(core.cluster_size()),
                ..Default::default()
            };
        };

        let block_size = u64::from(stats.cluster_size());
        StatFs {
            filesystem_type: 0x4d44,
            block_size,
            total_bytes: u64::from(stats.total_clusters()) * block_size,
            used_bytes: u64::from(stats.total_clusters().saturating_sub(stats.free_clusters()))
                * block_size,
            ..Default::default()
        }
    }

    fn read_only(&self) -> bool {
        !self.storage.claim.writable()
    }

    /// Flushes directory and allocation metadata, followed by device data.
    fn sync(&self) -> Result<()> {
        if self.read_only() {
            return Ok(());
        }
        self.state
            .lock()
            .core
            .as_ref()
            .ok_or(Error::Io)?
            .flush()
            .map_err(error)
    }
}

impl Drop for Fat32 {
    /// Finishes FAT metadata and flushes the clean-volume flag before release.
    fn drop(&mut self) {
        if let Some(core) = self.state.get_mut().core.take() {
            let read_only = self.read_only();
            self.storage
                .discard_unmount_writes
                .store(read_only, Ordering::Relaxed);

            if let Err(failure) = core.unmount() {
                log::error!("fat32 unmount: {failure}");
            }
            if !read_only && let Err(failure) = self.storage.claim.device().flush() {
                log::error!("fat32 flush: {failure:?}");
            }
        }
    }
}

impl Node {
    /// Pins the volume while performing an operation on an entry.
    fn filesystem(&self) -> Result<Arc<Fat32>> {
        self.filesystem.upgrade().ok_or(Error::Io)
    }

    fn writable_filesystem(&self) -> Result<Arc<Fat32>> {
        let filesystem = self.filesystem()?;
        if filesystem.read_only() {
            return Err(Error::ReadOnly);
        }
        Ok(filesystem)
    }

    /// Opens the recorded directory by walking its canonical components.
    fn directory<'volume>(&self, core: &'volume Core) -> Result<Directory<'volume>> {
        let mut names = Vec::new();
        let mut parent = {
            let location = self.location.lock();

            if location.removed {
                return Err(Error::NotFound);
            }
            if location.parent.is_some() {
                names.push(location.name.clone());
            }
            location.parent.clone()
        };

        while let Some(vnode) = parent {
            let node = vnode.operations_as::<Self>().ok_or(Error::Io)?;
            let location = node.location.lock();

            if location.removed {
                return Err(Error::NotFound);
            }
            if location.parent.is_some() {
                names.push(location.name.clone());
            }
            parent = location.parent.clone();
        }

        let mut dir = core.root_dir();

        for name in names.iter().rev() {
            dir = dir.open_dir(name).map_err(error)?;
        }

        Ok(dir)
    }

    /// Finds this vnode's actual directory entry and checks that it still exists.
    fn entry<'volume>(&self, core: &'volume Core) -> Result<Entry<'volume>> {
        let (parent, name) = {
            let location = self.location.lock();

            if location.removed {
                return Err(Error::NotFound);
            }
            (
                location.parent.clone().ok_or(Error::InvalidArgument)?,
                location.name.clone(),
            )
        };

        let directory = parent
            .operations_as::<Self>()
            .ok_or(Error::Io)?
            .directory(core)?;
        find(&directory, &name)
    }

    /// Opens a regular stream and checks the FAT read-only attribute for mutations.
    fn file<'volume>(&self, core: &'volume Core, write: bool) -> Result<(File<'volume>, u64)> {
        let entry = self.entry(core)?;

        if entry.is_dir() {
            return Err(Error::IsDirectory);
        }

        if write
            && entry
                .attributes()
                .contains(fatfs::FileAttributes::READ_ONLY)
        {
            return Err(Error::PermissionDenied);
        }

        Ok((entry.to_file(), entry.len()))
    }

    /// Builds Unix-style metadata from the type, size, and FAT attributes.
    fn attributes(&self, vnode: &Vnode, core: &Core, mount_read_only: bool) -> Result<VnodeAttr> {
        let (size, read_only, accessed, modified) = if self.number == ROOT {
            (0, false, 0, 0)
        } else {
            let entry = self.entry(core)?;
            (
                entry.len(),
                entry
                    .attributes()
                    .contains(fatfs::FileAttributes::READ_ONLY),
                nanos(DateTime::new(entry.accessed(), Time::new(0, 0, 0, 0))),
                nanos(entry.modified()),
            )
        };
        let kind = vnode.kind();
        Ok(VnodeAttr {
            key: vnode.key(),
            kind,
            uid: 0,
            gid: 0,
            size,
            mode: if mount_read_only || read_only {
                0o555
            } else {
                0o755
            },
            links: if kind == VnodeKind::Directory { 2 } else { 1 },
            accessed_ns: accessed,
            modified_ns: modified,
            changed_ns: modified,
        })
    }

    /// Returns the bytes read and the number available at this position.
    fn read_range(
        &self,
        filesystem: &Fat32,
        offset: u64,
        bytes: &mut [u8],
    ) -> Result<(usize, usize)> {
        let volume = filesystem.state.lock();
        let (mut file, size) = self.file(volume.core.as_ref().ok_or(Error::Io)?, false)?;

        if offset >= size {
            return Ok((0, 0));
        }

        if file.seek(SeekFrom::Start(offset)).map_err(error)? != offset {
            return Err(Error::Io);
        }
        let expected = bytes.len().min((size - offset) as usize);
        let read = read_bytes(&mut file, &mut bytes[..expected])?;

        Ok((read, expected))
    }

    /// Serializes writes and EOF selection while allowing user-buffer faults
    /// to read from the volume between chunks.
    fn write(&self, offset: Option<u64>, source: &IoSource<'_>) -> Result<(usize, u64)> {
        let filesystem = self.writable_filesystem()?;
        let _writer = self.mapping.transfer.write();
        let size = {
            let volume = filesystem.state.lock();
            self.file(volume.core.as_ref().ok_or(Error::Io)?, true)?.1
        };
        let offset = offset.unwrap_or(size);

        if source.is_empty() {
            return Ok((0, offset));
        }
        if offset
            .checked_add(source.len() as u64)
            .is_none_or(|end| end > u32::MAX as u64)
        {
            return Err(Error::FileTooLarge);
        }

        let written = staged_write(source, |done, bytes| {
            let start = offset + done as u64;
            let volume = filesystem.state.lock();
            let (mut file, size) = self.file(volume.core.as_ref().ok_or(Error::Io)?, true)?;
            file.seek(SeekFrom::Start(start.min(size))).map_err(error)?;

            let result = (|| {
                if start > size {
                    extend(&mut file, start - size)?;
                }

                write_bytes(&mut file, bytes)
            })();

            let result = match result {
                Err(failure) if start > size => shrink(&mut file, size).and(Err(failure)),
                Ok(written) => file.flush().map_err(error).map(|()| written),
                result => result,
            };
            let length = match result {
                Ok(written) => size.max(start + written as u64),
                Err(_) => file.seek(SeekFrom::End(0)).unwrap_or(size),
            };
            self.mapping
                .refresh(start, start + bytes.len() as u64, length);

            result
        })?;

        Ok((written, offset + written as u64))
    }
}

impl VnodeOps for Node {
    /// Supports checked downcasts within this adapter.
    fn as_any(&self) -> &dyn Any {
        self
    }

    /// Resolves every lookup against the FAT core so aliases cannot remain stale.
    fn cache_names(&self) -> bool {
        false
    }

    /// Returns synthetic Unix metadata for a FAT entry.
    fn getattr(&self, vnode: &Vnode) -> Result<VnodeAttr> {
        let filesystem = self.filesystem()?;
        let volume = filesystem.state.lock();
        self.attributes(
            vnode,
            volume.core.as_ref().ok_or(Error::Io)?,
            filesystem.read_only(),
        )
    }

    /// Applies changes representable by FAT32's size and read-only fields.
    fn setattr(&self, vnode: &Vnode, attrs: SetAttr) -> Result<()> {
        let filesystem = self.writable_filesystem()?;
        if attrs.uid.is_some_and(|uid| uid != 0) || attrs.gid.is_some_and(|gid| gid != 0) {
            return Err(Error::Unsupported);
        }
        let metadata =
            attrs.mode.is_some() || attrs.accessed_ns.is_some() || attrs.modified_ns.is_some();
        if metadata && vnode.kind() != VnodeKind::Regular {
            return Err(Error::Unsupported);
        }

        if let Some(size) = attrs.size {
            self.truncate(vnode, size)?;
        }

        if metadata {
            let _writer = self.mapping.transfer.write();
            let volume = filesystem.state.lock();
            let (mut file, _) = self.file(volume.core.as_ref().ok_or(Error::Io)?, false)?;

            if let Some(mode) = attrs.mode {
                let mut attributes = file.attributes();
                attributes.set(fatfs::FileAttributes::READ_ONLY, mode & 0o222 == 0);
                file.set_attributes(attributes);
            }

            if let Some(accessed) = attrs.accessed_ns {
                file.set_accessed(timestamp(accessed).date);
            }

            if let Some(modified) = attrs.modified_ns {
                file.set_modified(timestamp(modified));
            }

            file.flush().map_err(error)?;
        }

        Ok(())
    }

    /// Pins live FAT entries so unlink cannot reclaim clusters underneath I/O.
    fn open(&self, vnode: &Vnode, flags: u32) -> Result<usize> {
        let filesystem = self.filesystem()?;
        let volume = filesystem.state.lock();
        if super::OpenFlags::from_bits_retain(flags).contains(super::OpenFlags::WRITE) {
            if filesystem.read_only() {
                return Err(Error::ReadOnly);
            }
            self.file(volume.core.as_ref().ok_or(Error::Io)?, true)?;
        } else {
            self.attributes(
                vnode,
                volume.core.as_ref().ok_or(Error::Io)?,
                filesystem.read_only(),
            )?;
        }

        let mut location = self.location.lock();
        location.opens = location.opens.checked_add(1).ok_or(Error::Busy)?;
        Ok(0)
    }

    /// Releases one live open context.
    fn close(&self, _vnode: &Vnode, _context: usize, _flags: u32) {
        let mut location = self.location.lock();
        debug_assert!(location.opens != 0);
        location.opens -= 1;
    }

    /// Resolves both long names and case-insensitive DOS aliases.
    fn lookup(&self, directory: &Vnode, name: &[u8]) -> Result<Vnode> {
        if directory.kind() != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }
        let name = component(name)?;
        let filesystem = self.filesystem()?;
        let mut volume = filesystem.state.lock();
        let Volume { core, identities } = &mut *volume;
        let dir = self.directory(core.as_ref().ok_or(Error::Io)?)?;
        let entry = find(&dir, name)?;
        let canonical = entry.file_name();
        let number = identities.number(self.number, &canonical)?;
        filesystem.node(number, kind(&entry), Some(directory.clone()), canonical)
    }

    /// Pins the directory's current parent.
    fn parent(&self, directory: &Vnode) -> Result<Vnode> {
        let location = self.location.lock();
        Ok(location.parent.clone().unwrap_or_else(|| directory.clone()))
    }

    /// Publishes a regular file or directory with a FAT-compatible name.
    fn create(
        &self,
        directory: &Vnode,
        name: &[u8],
        create: CreateKind,
        _permissions: Permissions,
    ) -> Result<Vnode> {
        let filesystem = self.writable_filesystem()?;
        let requested = component(name)?;
        let mut volume = filesystem.state.lock();
        let Volume { core, identities } = &mut *volume;
        let dir = self.directory(core.as_ref().ok_or(Error::Io)?)?;

        match find(&dir, requested) {
            Ok(_) => return Err(Error::AlreadyExists),
            Err(Error::NotFound) => {}
            Err(failure) => return Err(failure),
        }

        match create {
            CreateKind::Directory => {
                dir.create_dir(requested).map_err(error)?;
            }
            CreateKind::Regular => {
                dir.create_file(requested)
                    .map_err(error)?
                    .flush()
                    .map_err(error)?;
            }
            _ => return Err(Error::Unsupported),
        }

        let entry = find(&dir, requested)?;
        let canonical = entry.file_name();
        let number = identities.number(self.number, &canonical)?;
        filesystem.node(number, kind(&entry), Some(directory.clone()), canonical)
    }

    /// Removes an unpinned file or an empty directory and releases its clusters.
    fn unlink(&self, directory: &Vnode, name: &[u8], remove_directory: bool) -> Result<()> {
        let filesystem = self.writable_filesystem()?;
        let target = self.lookup(directory, name)?;
        let node = target.operations_as::<Self>().ok_or(Error::Io)?;

        if (target.kind() == VnodeKind::Directory) != remove_directory {
            return Err(if remove_directory {
                Error::NotDirectory
            } else {
                Error::IsDirectory
            });
        }

        let mut volume = filesystem.state.lock();
        let Volume { core, identities } = &mut *volume;
        let dir = self.directory(core.as_ref().ok_or(Error::Io)?)?;
        let mut location = node.location.lock();

        if location.opens != 0 || node.mapping.is_mapped() {
            return Err(Error::Busy);
        }

        dir.remove(&location.name).map_err(error)?;
        identities.remove(self.number, &location.name, node.number);
        location.removed = true;

        Ok(())
    }

    /// Moves an entry and updates live identities after the on-disk rename.
    fn rename(
        &self,
        source: &Vnode,
        source_name: &[u8],
        destination: &Vnode,
        new_name: &[u8],
    ) -> Result<()> {
        if source.key().filesystem != destination.key().filesystem {
            return Err(Error::CrossDevice);
        }
        let filesystem = self.writable_filesystem()?;

        let new_name = component(new_name)?;
        let target = self.lookup(source, source_name)?;
        let node = target.operations_as::<Self>().ok_or(Error::Io)?;
        let dest = destination
            .operations_as::<Self>()
            .ok_or(Error::CrossDevice)?;
        let mut volume = filesystem.state.lock();
        let Volume { core, identities } = &mut *volume;
        let core = core.as_ref().ok_or(Error::Io)?;
        let mut ancestor = Some(destination.clone());

        while let Some(vnode) = ancestor {
            if vnode.key() == target.key() {
                return Err(Error::InvalidArgument);
            }

            let entry = vnode.operations_as::<Self>().ok_or(Error::Io)?;
            ancestor = entry.location.lock().parent.clone();
        }

        let source_dir = self.directory(core)?;
        let destination_dir = dest.directory(core)?;
        let mut location = node.location.lock();
        let old_name = location.name.clone();

        let replaced = match find(&destination_dir, new_name) {
            Ok(entry) if dest.number == self.number && entry.file_name() == old_name => {
                return Ok(());
            }
            Ok(entry) => {
                if entry.is_dir() != (target.kind() == VnodeKind::Directory) {
                    return Err(if entry.is_dir() {
                        Error::IsDirectory
                    } else {
                        Error::NotDirectory
                    });
                }
                if entry.is_dir() {
                    require_empty(&entry.to_dir())?;
                }

                let canonical = entry.file_name();
                let number = identities.number(dest.number, &canonical)?;
                let vnode = filesystem.node(
                    number,
                    kind(&entry),
                    Some(destination.clone()),
                    canonical.clone(),
                )?;
                let replaced_node = vnode.operations_as::<Self>().ok_or(Error::Io)?;

                if replaced_node.location.lock().opens != 0 || replaced_node.mapping.is_mapped() {
                    return Err(Error::Busy);
                }

                let backup = backup_name(&destination_dir, number)?;
                reserve_slot(&destination_dir, &backup)?;
                destination_dir
                    .rename(&canonical, &destination_dir, &backup)
                    .map_err(error)?;
                Some((vnode, canonical, backup))
            }
            Err(Error::NotFound) => None,
            Err(failure) => return Err(failure),
        };

        let rename = reserve_slot(&destination_dir, new_name).and_then(|()| {
            source_dir
                .rename(&old_name, &destination_dir, new_name)
                .map_err(error)
        });

        if let Err(failure) = rename {
            if let Some((_, previous, backup)) = &replaced
                && let Err(restore) = destination_dir.rename(backup, &destination_dir, previous)
            {
                log::error!(
                    "fat32 could not restore destination {previous} from {backup}: {restore}"
                );
                return Err(Error::Io);
            }
            return Err(failure);
        }

        if let Some((vnode, previous, backup)) = replaced {
            let retired = vnode
                .operations_as::<Self>()
                .expect("fat32 replacement identity");
            retired.location.lock().removed = true;
            identities.remove(dest.number, &previous, retired.number);

            if let Err(failure) = destination_dir.remove(&backup) {
                log::error!("fat32 could not remove replaced entry {backup}: {failure}");
            }
        }
        let canonical = find(&destination_dir, new_name)?.file_name();

        if let Some(entries) = identities.directories.get_mut(&self.number) {
            entries.remove(&old_name);
        }
        identities
            .directories
            .entry(dest.number)
            .or_default()
            .insert(canonical.clone(), node.number);
        location.name = canonical;
        location.parent = Some(destination.clone());

        Ok(())
    }

    /// Reads regular file data without holding the volume lock across faults.
    fn read_at(&self, _vnode: &Vnode, offset: u64, sink: &mut IoSink<'_>) -> Result<usize> {
        let filesystem = self.filesystem()?;
        let _reader = self.mapping.transfer.read();
        staged_read(sink, |done, bytes| {
            let position = offset.checked_add(done as u64).ok_or(Error::FileTooLarge)?;
            self.read_range(&filesystem, position, bytes)
                .map(|(read, _)| read)
        })
    }

    /// Retains the entry and mount for private and shared read-only mappings.
    fn mapping_object(
        &self,
        vnode: &Vnode,
        _context: usize,
        offset: u64,
        length: u64,
    ) -> Result<(Arc<VmObject>, u64)> {
        let filesystem = self.filesystem()?;
        let volume = filesystem.state.lock();
        let size = self.file(volume.core.as_ref().ok_or(Error::Io)?, false)?.1;

        self.mapping.mapping(
            size,
            offset,
            length,
            MappedPager {
                vnode: vnode.clone(),
                filesystem: filesystem.clone(),
                read: |vnode: &Vnode, filesystem: &Fat32, position, bytes: &mut [u8]| {
                    let node = vnode.operations_as::<Self>().ok_or(Error::Io)?;
                    let (read, expected) = node.read_range(filesystem, position, bytes)?;

                    if read != expected {
                        return Err(Error::Io);
                    }

                    Ok(read)
                },
            },
        )
    }

    /// Writes bytes at a supplied position and initializes any new gap.
    fn write_at(&self, _vnode: &Vnode, offset: u64, source: &IoSource<'_>) -> Result<usize> {
        self.write(Some(offset), source).map(|(written, _)| written)
    }

    /// Appends bytes while keeping EOF selection atomic with the write.
    fn append(&self, _vnode: &Vnode, source: &IoSource<'_>) -> Result<(usize, u64)> {
        self.write(None, source)
    }

    /// Truncates or zero-extends a regular file.
    fn truncate(&self, _vnode: &Vnode, size: u64) -> Result<()> {
        let filesystem = self.writable_filesystem()?;
        if size > u32::MAX as u64 {
            return Err(Error::FileTooLarge);
        }

        let _writer = self.mapping.transfer.write();
        let volume = filesystem.state.lock();
        let (mut file, old_size) = self.file(volume.core.as_ref().ok_or(Error::Io)?, true)?;
        file.seek(SeekFrom::Start(old_size.min(size)))
            .map_err(error)?;

        let result = if size < old_size {
            shrink(&mut file, size)
        } else {
            match extend(&mut file, size - old_size) {
                Ok(()) => file.flush().map_err(error),
                Err(failure) => shrink(&mut file, old_size).and(Err(failure)),
            }
        };
        let length = if result.is_ok() {
            size
        } else {
            file.seek(SeekFrom::End(0)).unwrap_or(old_size)
        };
        self.mapping
            .refresh(size.min(old_size), size.max(old_size), length);

        result
    }

    /// Takes a coherent executable snapshot under the volume lock.
    fn read_executable(&self, vnode: &Vnode) -> Result<(VnodeAttr, Vec<u8>)> {
        let filesystem = self.filesystem()?;
        let volume = filesystem.state.lock();
        let core = volume.core.as_ref().ok_or(Error::Io)?;
        let attrs = self.attributes(vnode, core, filesystem.read_only())?;
        let (mut file, size) = self.file(core, false)?;
        let mut bytes = zeroed(size.try_into().map_err(|_| Error::FileTooLarge)?)?;

        if read_bytes(&mut file, &mut bytes)? != bytes.len() {
            return Err(Error::Io);
        }

        Ok((attrs, bytes))
    }

    /// Iterates over the core's visible names and assigns mount-local vnode keys.
    fn readdir(
        &self,
        directory: &Vnode,
        cursor: u64,
        maximum: usize,
    ) -> Result<(Vec<DirEntry>, u64)> {
        let filesystem = self.filesystem()?;
        let mut volume = filesystem.state.lock();
        let Volume { core, identities } = &mut *volume;
        let dir = self.directory(core.as_ref().ok_or(Error::Io)?)?;
        let mut output = Vec::new();
        let mut next = cursor;

        for (name, vnode, cookie) in [
            (b".".as_slice(), directory.clone(), 1),
            (b"..", self.parent(directory)?, 2),
        ] {
            if cookie > next && output.len() < maximum {
                output.push(DirEntry {
                    name: name.into(),
                    key: vnode.key(),
                    kind: VnodeKind::Directory,
                    offset: cookie,
                });
                next = cookie;
            }
        }

        let mut index = 2u64;

        for entry in dir.iter() {
            if output.len() == maximum {
                break;
            }

            let entry = entry.map_err(error)?;
            let name = entry.file_name();
            if name == "." || name == ".." {
                continue;
            }

            index += 1;

            if index <= cursor {
                continue;
            }

            let number = identities.number(self.number, &name)?;
            next = index;
            output.push(DirEntry {
                name: name.into_bytes().into(),
                key: filesystem.key(number),
                kind: kind(&entry),
                offset: next,
            });
        }

        Ok((output, next))
    }

    /// Flushes the file and FAT metadata to the backing device.
    fn fsync(&self, _vnode: &Vnode) -> Result<()> {
        self.filesystem()?.sync()
    }
}

/// Validates the FAT32 layout and bounds it to the claimed device.
fn validate_boot_sector(device: &BlockDevice) -> Result<()> {
    let mut boot = [0; 512];

    if device.read_bytes(0, &mut boot).map_err(Error::from)? != boot.len() {
        return Err(Error::Io);
    }

    if boot[510..] != [0x55, 0xaa] {
        return Err(Error::InvalidArgument);
    }

    let bytes_per_sector = u32::from(le16(&boot, 11));
    let sectors_per_cluster = u32::from(boot[13]);
    let reserved = u32::from(le16(&boot, 14));
    let fats = boot[16];
    let root_entries = le16(&boot, 17);
    let total16 = le16(&boot, 19);
    let fat16 = le16(&boot, 22);
    let total_sectors = le32(&boot, 32);
    let fat_sectors = le32(&boot, 36);
    let flags = le16(&boot, 40);
    let version = le16(&boot, 42);
    let root_cluster = le32(&boot, 44) & 0x0fff_ffff;

    if !matches!(bytes_per_sector, 512 | 1024 | 2048 | 4096)
        || sectors_per_cluster == 0
        || !sectors_per_cluster.is_power_of_two()
        || sectors_per_cluster > 128
        || reserved == 0
        || fats == 0
        || root_entries != 0
        || total16 != 0
        || fat16 != 0
        || total_sectors == 0
        || fat_sectors == 0
        || version != 0
    {
        return Err(Error::InvalidArgument);
    }

    let first_data_sector = reserved
        .checked_add(
            u32::from(fats)
                .checked_mul(fat_sectors)
                .ok_or(Error::InvalidArgument)?,
        )
        .ok_or(Error::InvalidArgument)?;
    if first_data_sector >= total_sectors {
        return Err(Error::InvalidArgument);
    }

    let cluster_count = (total_sectors - first_data_sector) / sectors_per_cluster;

    if !(65_525..0x0fff_ffef).contains(&cluster_count)
        || !(2..cluster_count + 2).contains(&root_cluster)
    {
        return Err(Error::InvalidArgument);
    }

    let volume_bytes = u64::from(total_sectors) * u64::from(bytes_per_sector);
    let fat_bytes = u64::from(fat_sectors) * u64::from(bytes_per_sector);

    if volume_bytes > device.size_bytes() || u64::from(cluster_count + 2) * 4 > fat_bytes {
        return Err(Error::InvalidArgument);
    }

    let active_fat = if flags & 0x80 != 0 {
        (flags & 0x0f) as u8
    } else {
        0
    };

    if active_fat >= fats {
        return Err(Error::InvalidArgument);
    }

    Ok(())
}

/// Decodes fixed-width fields in the 512-byte FAT boot record.
fn le16(boot: &[u8; 512], offset: usize) -> u16 {
    u16::from_le_bytes([boot[offset], boot[offset + 1]])
}

fn le32(boot: &[u8; 512], offset: usize) -> u32 {
    u32::from_le_bytes([
        boot[offset],
        boot[offset + 1],
        boot[offset + 2],
        boot[offset + 3],
    ])
}

/// Rejects replacement of a directory containing a user entry.
fn require_empty(directory: &Directory<'_>) -> Result<()> {
    for entry in directory.iter() {
        let name = entry.map_err(error)?.file_name();
        if name != "." && name != ".." {
            return Err(Error::NotEmpty);
        }
    }

    Ok(())
}

/// Finds an unused short name under which a replacement can be held temporarily.
fn backup_name(directory: &Directory<'_>, number: u64) -> Result<String> {
    for displacement in 0..256 {
        let candidate = format!(
            "RX{:06X}.TMP",
            number.wrapping_add(displacement) & 0xff_ffff
        );
        match find(directory, &candidate) {
            Ok(_) => {}
            Err(Error::NotFound) => return Ok(candidate),
            Err(failure) => return Err(failure),
        }
    }

    Err(Error::NoSpace)
}

/// Validates the name and ensures slots exist before the FAT core withdraws the source.
fn reserve_slot(directory: &Directory<'_>, name: &str) -> Result<()> {
    directory.create_file(name).map_err(error)?;
    directory.remove(name).map_err(error)
}

/// Matches a long name or a case-insensitive short alias within a directory.
fn find<'volume>(directory: &Directory<'volume>, name: &str) -> Result<Entry<'volume>> {
    for entry in directory.iter() {
        let entry = entry.map_err(error)?;

        if equivalent(&entry.file_name(), name) || equivalent(&entry.short_file_name(), name) {
            return Ok(entry);
        }
    }

    Err(Error::NotFound)
}

/// Compares the Unicode case folds used by the FAT core.
fn equivalent(left: &str, right: &str) -> bool {
    left.eq_ignore_ascii_case(right)
        || left
            .chars()
            .flat_map(char::to_uppercase)
            .eq(right.chars().flat_map(char::to_uppercase))
}

/// Checks the VFS component and translates it to the FAT library's UTF-8 API.
fn component(name: &[u8]) -> Result<&str> {
    super::path::validate_leaf_name(name)?;
    str::from_utf8(name).map_err(|_| Error::InvalidArgument)
}

/// Maps a FAT directory or ordinary file to its VFS type.
fn kind(entry: &Entry<'_>) -> VnodeKind {
    if entry.is_dir() {
        VnodeKind::Directory
    } else {
        VnodeKind::Regular
    }
}

/// Reads across cluster boundaries until the buffer fills or EOF is reached.
fn read_bytes(file: &mut File<'_>, mut bytes: &mut [u8]) -> Result<usize> {
    let mut total = 0;

    while !bytes.is_empty() {
        match file.read(bytes).map_err(error) {
            Ok(0) => break,
            Ok(count) => {
                total += count;
                bytes = &mut bytes[count..];
            }
            Err(_) if total != 0 => break,
            Err(failure) => return Err(failure),
        }
    }

    Ok(total)
}

/// Writes across clusters and reports completed bytes if allocation or I/O fails.
fn write_bytes(file: &mut File<'_>, mut bytes: &[u8]) -> Result<usize> {
    let mut total = 0;

    while !bytes.is_empty() {
        match file.write(bytes).map_err(error) {
            Ok(0) if total == 0 => return Err(Error::NoSpace),
            Ok(0) => break,
            Ok(count) => {
                total += count;
                bytes = &bytes[count..];
            }
            Err(_) if total != 0 => break,
            Err(failure) => return Err(failure),
        }
    }

    Ok(total)
}

/// Shrinks and publishes the file length after releasing unused clusters.
fn shrink(file: &mut File<'_>, size: u64) -> Result<()> {
    file.seek(SeekFrom::Start(size)).map_err(error)?;
    file.truncate().map_err(error)?;
    file.flush().map_err(error)
}

/// Writes zeros to extend a FAT file through a newly reachable byte range.
fn extend(file: &mut File<'_>, mut length: u64) -> Result<()> {
    let zeros = [0; 4096];

    while length != 0 {
        let count = length.min(zeros.len() as u64) as usize;
        file.write_all(&zeros[..count]).map_err(error)?;
        length -= count as u64;
    }

    Ok(())
}

/// Returns the number of days in a Gregorian month.
fn month_length(year: u16, month: u16) -> i64 {
    match month {
        2 => {
            28 + i64::from(
                year.is_multiple_of(4) && (!year.is_multiple_of(100) || year.is_multiple_of(400)),
            )
        }
        4 | 6 | 9 | 11 => 30,
        _ => 31,
    }
}

/// Converts Unix nanoseconds to FAT's limited calendar range.
fn timestamp(ns: i64) -> DateTime {
    const FIRST_DAY: i64 = 315_532_800;
    const LAST_SECOND: i64 = 4_354_819_199;
    let seconds = ns.div_euclid(1_000_000_000).clamp(FIRST_DAY, LAST_SECOND);
    let mut days = (seconds - FIRST_DAY) / 86_400;
    let mut year = 1980;
    let mut month = 1;

    loop {
        let length = 337 + month_length(year, 2);
        if days < length {
            break;
        }
        days -= length;
        year += 1;
    }

    while days >= month_length(year, month) {
        days -= month_length(year, month);
        month += 1;
    }

    let day = seconds % 86_400;
    DateTime::new(
        Date::new(year, month, days as u16 + 1),
        Time::new(
            (day / 3600) as u16,
            (day / 60 % 60) as u16,
            (day % 60) as u16,
            0,
        ),
    )
}

/// Converts a valid FAT calendar date to Unix nanoseconds.
fn nanos(value: DateTime) -> i64 {
    let Date {
        year, month, day, ..
    } = value.date;

    if !(1980..=2107).contains(&year)
        || !(1..=12).contains(&month)
        || day == 0
        || i64::from(day) > month_length(year, month)
    {
        return 0;
    }

    let years: i64 = (1980..year).map(|year| 337 + month_length(year, 2)).sum();
    let months: i64 = (1..month).map(|month| month_length(year, month)).sum();
    let seconds = 315_532_800
        + (years + months + i64::from(day) - 1) * 86_400
        + i64::from(value.time.hour) * 3600
        + i64::from(value.time.min) * 60
        + i64::from(value.time.sec);
    seconds * 1_000_000_000
}

/// Preserves errors from the mounted FAT volume and block adapter.
fn error(failure: fatfs::Error<Error>) -> Error {
    match failure {
        fatfs::Error::Io(error) => error,
        fatfs::Error::NotFound => Error::NotFound,
        fatfs::Error::AlreadyExists => Error::AlreadyExists,
        fatfs::Error::DirectoryIsNotEmpty => Error::NotEmpty,
        fatfs::Error::NotEnoughSpace => Error::NoSpace,
        fatfs::Error::InvalidFileNameLength => Error::NameTooLong,
        fatfs::Error::UnsupportedFileNameCharacter | fatfs::Error::InvalidInput => {
            Error::InvalidArgument
        }
        _ => Error::Io,
    }
}
