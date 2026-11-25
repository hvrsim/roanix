//! Sparse temporary filesystem backed by unified page-cache objects.

use alloc::{
    boxed::Box,
    collections::BTreeMap,
    sync::{Arc, Weak},
    vec::Vec,
};
use core::{
    any::Any,
    cmp,
    sync::atomic::{AtomicU64, Ordering},
};

use crate::{
    mem::{self, IoSink, IoSource, ObjectKind, PAGE_SIZE, PageAccount, VmObject},
    sys::{
        smp::IrqSpinLock,
        sync::{Mutex, Once, RwLock},
    },
};

use super::{
    error::{Error, Result},
    path,
    vnode::{
        CreateKind, DirEntry, FileSystem, FileTimes, FilesystemId, NodeId, Permissions, SetAttr,
        StatFs, Vnode, VnodeAttr, VnodeKey, VnodeKind, VnodeOps, VnodeWeak,
    },
};

const TMPFS_NAME: &str = "tmpfs";

/// Share of usable physical memory one tmpfs mount may commit.
///
/// An unbounded memory filesystem lets any process exhaust kernel memory, so
/// every mount is capped like a conventional tmpfs default.
const TMPFS_MEMORY_NUMERATOR: u64 = 1;
const TMPFS_MEMORY_DENOMINATOR: u64 = 2;

/// Fallback page limit when physical memory statistics are unavailable.
const TMPFS_FALLBACK_PAGES: u64 = 4096;

/// Bound on ancestor walks used by rename cycle detection.
const MAX_DIRECTORY_DEPTH: usize = 4096;

fn default_page_limit() -> u64 {
    mem::phys::stats()
        .map(|stats| {
            (stats.total_pages as u64).saturating_mul(TMPFS_MEMORY_NUMERATOR)
                / TMPFS_MEMORY_DENOMINATOR
        })
        .unwrap_or(0)
        .max(TMPFS_FALLBACK_PAGES)
}

/// Memory-backed filesystem instance.
pub struct Tmpfs {
    id: FilesystemId,
    next_node: AtomicU64,
    page_account: Arc<PageAccount>,
    used_nodes: AtomicU64,
    rename_lock: Mutex<()>,
    root: Once<Vnode>,
}

struct TmpfsNode {
    filesystem: Weak<Tmpfs>,
    kind: VnodeKind,
    permissions: IrqSpinLock<Permissions>,
    links: AtomicU64,
    size: AtomicU64,
    times: FileTimes,
    data: TmpfsData,
}

enum TmpfsData {
    Socket,
    Fifo(super::fifo::Fifo),
    // Shared reads may fault and copy concurrently. Length-changing writes,
    // append and truncate remain exclusive to preserve their ordering.
    File(RwLock<TmpfsFile>),
    Directory(TmpfsDirectory),
    Symlink(Arc<VmObject>),
}

struct TmpfsFile {
    object: Arc<VmObject>,
    shared_writers: Weak<()>,
}

struct TmpfsDirectory {
    parent: IrqSpinLock<VnodeWeak>,
    contents: Mutex<TmpfsDirectoryData>,
}

struct TmpfsDirectoryData {
    /// Name index. Names are shared with `cookies` so a directory entry costs
    /// one name allocation rather than two.
    entries: BTreeMap<Arc<[u8]>, TmpfsDirEntry>,
    cookies: BTreeMap<u64, Arc<[u8]>>,
    next_cookie: u64,
}

struct TmpfsDirEntry {
    vnode: Vnode,
    cookie: u64,
}

impl TmpfsDirectoryData {
    fn get(&self, name: &[u8]) -> Option<&Vnode> {
        self.entries.get(name).map(|entry| &entry.vnode)
    }

    fn contains_key(&self, name: &[u8]) -> bool {
        self.entries.contains_key(name)
    }

    fn insert(&mut self, name: &[u8], vnode: Vnode) -> Result<()> {
        if self.entries.contains_key(name) {
            return Err(Error::AlreadyExists);
        }
        self.ensure_insert_capacity()?;
        let cookie = self.next_cookie;
        self.next_cookie += 1;
        let name = Arc::<[u8]>::from(name);
        self.cookies.insert(cookie, name.clone());
        self.entries.insert(name, TmpfsDirEntry { vnode, cookie });
        Ok(())
    }

    fn ensure_insert_capacity(&self) -> Result<()> {
        self.next_cookie.checked_add(1).ok_or(Error::NoSpace)?;
        Ok(())
    }

    fn remove(&mut self, name: &[u8]) -> Option<Vnode> {
        let entry = self.entries.remove(name)?;
        self.cookies.remove(&entry.cookie);
        Some(entry.vnode)
    }

    fn rename_within(&mut self, source_name: &[u8], target_name: &[u8]) -> Result<Vnode> {
        let entry = self.entries.remove(source_name).ok_or(Error::NotFound)?;
        self.cookies.remove(&entry.cookie);
        let target_name = Arc::<[u8]>::from(target_name);
        self.cookies.insert(entry.cookie, target_name.clone());
        let vnode = entry.vnode.clone();
        self.entries.insert(target_name, entry);
        Ok(vnode)
    }

    fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

impl Tmpfs {
    /// Creates an empty tmpfs filesystem limited to a share of physical memory.
    pub fn new() -> Result<Arc<Self>> {
        Self::with_page_limit(default_page_limit())
    }

    /// Creates an empty tmpfs filesystem that may commit at most `pages`.
    pub fn with_page_limit(pages: u64) -> Result<Arc<Self>> {
        let filesystem = Arc::new(Self {
            id: FilesystemId::allocate(),
            next_node: AtomicU64::new(1),
            page_account: PageAccount::new(pages),
            used_nodes: AtomicU64::new(0),
            rename_lock: Mutex::new(()),
            root: Once::new(),
        });
        let root = filesystem.allocate_node(
            CreateKind::Directory,
            Permissions::root(0o755),
            VnodeWeak::new(),
        )?;
        filesystem.root.call_once(|| root);
        Ok(filesystem)
    }

    fn allocate_node(
        self: &Arc<Self>,
        kind: CreateKind,
        permissions: Permissions,
        parent: VnodeWeak,
    ) -> Result<Vnode> {
        let id = NodeId::new(self.next_node.fetch_add(1, Ordering::Relaxed));
        let (vnode_kind, size, links, data) = match kind {
            CreateKind::Fifo => (
                VnodeKind::Fifo,
                0,
                1,
                TmpfsData::Fifo(super::fifo::Fifo::new()),
            ),
            CreateKind::Socket => (VnodeKind::Socket, 0, 1, TmpfsData::Socket),
            CreateKind::Regular => (
                VnodeKind::Regular,
                0,
                1,
                TmpfsData::File(RwLock::new(TmpfsFile {
                    object: VmObject::with_page_account(
                        ObjectKind::Vnode,
                        self.page_account.clone(),
                    ),
                    shared_writers: Weak::new(),
                })),
            ),
            CreateKind::Directory => (
                VnodeKind::Directory,
                0,
                2,
                TmpfsData::Directory(TmpfsDirectory {
                    parent: IrqSpinLock::new(parent),
                    contents: Mutex::new(TmpfsDirectoryData {
                        entries: BTreeMap::new(),
                        cookies: BTreeMap::new(),
                        next_cookie: 2,
                    }),
                }),
            ),
            CreateKind::Symlink(target) => {
                let size = target.len() as u64;
                let object =
                    VmObject::with_page_account(ObjectKind::Vnode, self.page_account.clone());
                let written = match object.write_at(0, &target) {
                    Ok(written) => written,
                    Err(error) => return Err(Error::from(error)),
                };
                if written != target.len() {
                    return Err(Error::NoSpace);
                }
                (VnodeKind::Symlink, size, 1, TmpfsData::Symlink(object))
            }
        };
        let node = TmpfsNode {
            filesystem: Arc::downgrade(self),
            kind: vnode_kind,
            permissions: IrqSpinLock::new(permissions),
            links: AtomicU64::new(links),
            size: AtomicU64::new(size),
            times: FileTimes::new(),
            data,
        };
        let vnode = Vnode::new(
            VnodeKey {
                filesystem: self.id,
                node: id,
            },
            vnode_kind,
            Box::new(node),
        );
        self.used_nodes.fetch_add(1, Ordering::AcqRel);
        Ok(vnode)
    }
}

impl FileSystem for Tmpfs {
    fn id(&self) -> FilesystemId {
        self.id
    }

    fn name(&self) -> &'static str {
        TMPFS_NAME
    }

    fn root(&self) -> Vnode {
        self.root
            .get()
            .cloned()
            .expect("tmpfs: root not initialized")
    }

    fn statfs(&self) -> StatFs {
        StatFs {
            filesystem_type: 0x0102_1994,
            block_size: PAGE_SIZE,
            total_bytes: self
                .page_account
                .limit()
                .unwrap_or(u64::MAX)
                .saturating_mul(PAGE_SIZE),
            used_bytes: self.page_account.used().saturating_mul(PAGE_SIZE),
            total_nodes: u64::MAX,
            used_nodes: self.used_nodes.load(Ordering::Acquire),
        }
    }
}

impl TmpfsNode {
    fn filesystem(&self) -> Result<Arc<Tmpfs>> {
        self.filesystem.upgrade().ok_or(Error::Io)
    }

    fn directory(&self) -> Result<&TmpfsDirectory> {
        match &self.data {
            TmpfsData::Directory(directory) => Ok(directory),
            _ => Err(Error::NotDirectory),
        }
    }

    fn file(&self) -> Result<&RwLock<TmpfsFile>> {
        match &self.data {
            TmpfsData::File(file) => Ok(file),
            TmpfsData::Directory(_) => Err(Error::IsDirectory),
            TmpfsData::Symlink(_) | TmpfsData::Socket | TmpfsData::Fifo(_) => {
                Err(Error::InvalidArgument)
            }
        }
    }

    fn touch_accessed(&self) {
        self.times.touch_accessed();
    }

    fn touch_modified(&self) {
        self.times.touch_modified();
    }

    fn touch_changed(&self) {
        self.times.touch_changed();
    }

    // The file lock orders content changes and writable mapping admission with
    // the permission snapshot used by exec.
    fn clear_set_id(&self) {
        self.permissions.lock().mode &= !0o6000;
    }

    fn write_locked(
        &self,
        file: &mut TmpfsFile,
        offset: u64,
        source: &IoSource<'_>,
    ) -> Result<usize> {
        offset
            .checked_add(source.len() as u64)
            .ok_or(Error::FileTooLarge)?;
        self.clear_set_id();
        let written = file
            .object
            .write_from(offset, source)
            .map_err(Error::from)?;
        self.size
            .fetch_max(offset.saturating_add(written as u64), Ordering::AcqRel);
        self.touch_modified();
        Ok(written)
    }

    fn truncate_locked(&self, file: &mut TmpfsFile, size: u64) -> Result<()> {
        self.clear_set_id();
        file.object.truncate(size).map_err(Error::from)?;
        self.size.store(size, Ordering::Release);
        self.touch_modified();
        Ok(())
    }

    fn child_node(vnode: &Vnode) -> Result<&TmpfsNode> {
        vnode.operations_as::<TmpfsNode>().ok_or(Error::CrossDevice)
    }

    fn validate_same_filesystem(&self, vnode: &Vnode) -> Result<()> {
        let filesystem = self.filesystem()?;
        if vnode.key().filesystem != filesystem.id {
            return Err(Error::CrossDevice);
        }
        Ok(())
    }

    /// Rejects a directory move that would detach a cycle from the tree.
    ///
    /// The walk is bounded so that an unexpected parent cycle reports an error
    /// instead of spinning forever while the rename lock is held.
    fn ensure_directory_move_is_acyclic(source: &Vnode, target_directory: &Vnode) -> Result<()> {
        if source.kind() != VnodeKind::Directory {
            return Ok(());
        }

        let mut ancestor = target_directory.clone();
        for _ in 0..MAX_DIRECTORY_DEPTH {
            if ancestor == *source {
                return Err(Error::InvalidArgument);
            }
            let parent = ancestor.parent()?;
            if parent == ancestor {
                return Ok(());
            }
            ancestor = parent;
        }
        Err(Error::SymlinkLoop)
    }

    fn replace_target(target: Option<&Vnode>, source: &Vnode) -> Result<()> {
        let Some(target) = target else {
            return Ok(());
        };
        if target == source {
            return Ok(());
        }
        match (source.kind(), target.kind()) {
            (VnodeKind::Directory, VnodeKind::Directory) => {}
            (VnodeKind::Directory, _) => return Err(Error::NotDirectory),
            (_, VnodeKind::Directory) => return Err(Error::IsDirectory),
            _ => {}
        }
        Ok(())
    }

    fn remove_link(target: &Vnode) -> Result<()> {
        let node = Self::child_node(target)?;
        if target.kind() == VnodeKind::Directory {
            node.links.store(0, Ordering::Release);
        } else if node
            .links
            .try_update(Ordering::AcqRel, Ordering::Acquire, |links| {
                links.checked_sub(1)
            })
            .is_err()
        {
            return Err(Error::Io);
        }
        node.touch_changed();
        Ok(())
    }

    /// Drops one directory link from a parent, reporting corruption as an error
    /// rather than panicking the kernel.
    fn release_directory_link(parent: &TmpfsNode) -> Result<()> {
        parent
            .links
            .try_update(Ordering::AcqRel, Ordering::Acquire, |links| {
                (links > 2).then(|| links - 1)
            })
            .map(|_| ())
            .map_err(|_| Error::Io)
    }
}

impl VnodeOps for TmpfsNode {
    fn open(&self, _vnode: &Vnode, flags: u32) -> Result<usize> {
        if let TmpfsData::Fifo(fifo) = &self.data {
            return fifo.open(flags);
        }
        if self.kind == VnodeKind::Socket {
            Err(Error::Unsupported)
        } else {
            Ok(0)
        }
    }

    fn close(&self, _vnode: &Vnode, id: usize, _flags: u32) {
        if let TmpfsData::Fifo(fifo) = &self.data {
            fifo.close(id);
        }
    }
    fn read_at_with_flags(
        &self,
        vnode: &Vnode,
        id: usize,
        offset: u64,
        sink: &mut IoSink<'_>,
        flags: u32,
    ) -> Result<usize> {
        if let TmpfsData::Fifo(fifo) = &self.data {
            return fifo.read(id, sink, flags);
        }
        self.read_at(vnode, offset, sink)
    }
    fn write_at_with_flags(
        &self,
        vnode: &Vnode,
        id: usize,
        offset: u64,
        source: &IoSource<'_>,
        flags: u32,
    ) -> Result<usize> {
        if let TmpfsData::Fifo(fifo) = &self.data {
            return fifo.write(id, source, flags);
        }
        self.write_at(vnode, offset, source)
    }
    fn poll(
        &self,
        _vnode: &Vnode,
        id: usize,
        _offset: u64,
        events: super::PollEvents,
        flags: u32,
    ) -> Result<super::PollEvents> {
        if let TmpfsData::Fifo(fifo) = &self.data {
            return fifo.poll(id, events);
        }
        let mut ready = super::PollEvents::empty();
        let flags = super::OpenFlags::from_bits_retain(flags);
        if flags.contains(super::OpenFlags::READ) {
            ready |= events & (super::PollEvents::IN | super::PollEvents::RDNORM);
        }
        if flags.contains(super::OpenFlags::WRITE) {
            ready |= events & (super::PollEvents::OUT | super::PollEvents::WRNORM);
        }
        Ok(ready)
    }
    fn poll_events<'a>(
        &'a self,
        _vnode: &Vnode,
        id: usize,
        events: super::PollEvents,
        output: &mut Vec<crate::sys::event::EventSource<'a>>,
    ) -> bool {
        if let TmpfsData::Fifo(fifo) = &self.data {
            return fifo.events(id, events, output);
        }
        false
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn getattr(&self, vnode: &Vnode) -> Result<VnodeAttr> {
        let times = self.times.snapshot();
        let permissions = *self.permissions.lock();
        Ok(VnodeAttr {
            key: vnode.key(),
            kind: self.kind,
            size: self.size.load(Ordering::Acquire),
            links: self.links.load(Ordering::Acquire),
            mode: permissions.mode,
            uid: permissions.uid,
            gid: permissions.gid,
            accessed_ns: times.accessed_ns,
            modified_ns: times.modified_ns,
            changed_ns: times.changed_ns,
        })
    }

    fn setattr(&self, vnode: &Vnode, attr: SetAttr) -> Result<()> {
        if let Some(size) = attr.size {
            self.truncate(vnode, size)?;
        }
        if let TmpfsData::File(file) = &self.data {
            let file = file.write();
            if attr.mode.is_some_and(|mode| mode & 0o6000 != 0)
                && file.shared_writers.strong_count() != 0
            {
                return Err(Error::TextBusy);
            }
            self.permissions.lock().update(attr);
        } else {
            self.permissions.lock().update(attr);
        }
        self.times.update(attr);
        Ok(())
    }

    fn lookup(&self, _directory: &Vnode, name: &[u8]) -> Result<Vnode> {
        let directory_data = self.directory()?;
        if self.links.load(Ordering::Acquire) == 0 {
            return Err(Error::NotFound);
        }
        let child = directory_data
            .contents
            .lock()
            .get(name)
            .cloned()
            .ok_or(Error::NotFound)?;
        self.touch_accessed();
        Ok(child)
    }

    fn parent(&self, directory: &Vnode) -> Result<Vnode> {
        let directory_data = self.directory()?;
        Ok(directory_data
            .parent
            .lock()
            .upgrade()
            .unwrap_or_else(|| directory.clone()))
    }

    fn create(
        &self,
        directory: &Vnode,
        name: &[u8],
        kind: CreateKind,
        permissions: Permissions,
    ) -> Result<Vnode> {
        path::validate_leaf_name(name)?;
        let filesystem = self.filesystem()?;
        let directory_data = self.directory()?;
        let mut entries = directory_data.contents.lock();
        if self.links.load(Ordering::Acquire) == 0 {
            return Err(Error::NotFound);
        }
        if entries.contains_key(name) {
            return Err(Error::AlreadyExists);
        }
        entries.ensure_insert_capacity()?;

        let child = filesystem.allocate_node(kind, permissions, directory.downgrade())?;
        if child.kind() == VnodeKind::Directory {
            self.links.fetch_add(1, Ordering::AcqRel);
        }
        entries.insert(name, child.clone())?;
        self.touch_modified();
        Ok(child)
    }

    fn link(&self, _directory: &Vnode, name: &[u8], target: &Vnode) -> Result<()> {
        path::validate_leaf_name(name)?;
        self.validate_same_filesystem(target)?;
        if target.kind() == VnodeKind::Directory {
            return Err(Error::PermissionDenied);
        }

        let mut entries = self.directory()?.contents.lock();
        if self.links.load(Ordering::Acquire) == 0 {
            return Err(Error::NotFound);
        }
        if entries.contains_key(name) {
            return Err(Error::AlreadyExists);
        }
        entries.insert(name, target.clone())?;
        let target_node = Self::child_node(target)?;
        target_node.links.fetch_add(1, Ordering::AcqRel);
        target_node.touch_changed();
        self.touch_modified();
        Ok(())
    }

    fn unlink(&self, _directory: &Vnode, name: &[u8], remove_directory: bool) -> Result<()> {
        path::validate_leaf_name(name)?;
        let filesystem = self.filesystem()?;
        let _rename = remove_directory.then(|| filesystem.rename_lock.lock());
        let mut entries = self.directory()?.contents.lock();
        if self.links.load(Ordering::Acquire) == 0 {
            return Err(Error::NotFound);
        }
        let target = entries.get(name).cloned().ok_or(Error::NotFound)?;

        let target_directory_guard = match (remove_directory, target.kind()) {
            (true, VnodeKind::Directory) => {
                let guard = Self::child_node(&target)?.directory()?.contents.lock();
                if !guard.is_empty() {
                    return Err(Error::NotEmpty);
                }
                Some(guard)
            }
            (true, _) => return Err(Error::NotDirectory),
            (false, VnodeKind::Directory) => return Err(Error::IsDirectory),
            (false, _) => None,
        };

        entries.remove(name).ok_or(Error::Io)?;
        if target.kind() == VnodeKind::Directory {
            Self::release_directory_link(self)?;
        }
        Self::remove_link(&target)?;
        drop(target_directory_guard);
        self.touch_modified();
        Ok(())
    }

    fn rename(
        &self,
        source_directory: &Vnode,
        source_name: &[u8],
        target_directory: &Vnode,
        target_name: &[u8],
    ) -> Result<()> {
        path::validate_leaf_name(source_name)?;
        path::validate_leaf_name(target_name)?;
        self.validate_same_filesystem(target_directory)?;

        let filesystem = self.filesystem()?;
        let _rename = filesystem.rename_lock.lock();
        let target_node = Self::child_node(target_directory)?;
        let source_directory_data = self.directory()?;
        let target_directory_data = target_node.directory()?;

        if source_directory == target_directory {
            let mut entries = source_directory_data.contents.lock();
            if self.links.load(Ordering::Acquire) == 0 {
                return Err(Error::NotFound);
            }
            let source = entries.get(source_name).cloned().ok_or(Error::NotFound)?;
            if source_name == target_name {
                return Ok(());
            }
            let target = entries.get(target_name).cloned();
            Self::replace_target(target.as_ref(), &source)?;
            if target.as_ref() == Some(&source) {
                return Ok(());
            }
            let target_directory_guard = if target
                .as_ref()
                .is_some_and(|target| target.kind() == VnodeKind::Directory)
            {
                let guard = Self::child_node(target.as_ref().expect("tmpfs: missing target"))?
                    .directory()?
                    .contents
                    .lock();
                if !guard.is_empty() {
                    return Err(Error::NotEmpty);
                }
                Some(guard)
            } else {
                None
            };
            if let Some(target) = target.as_ref() {
                if target.kind() == VnodeKind::Directory {
                    Self::release_directory_link(self)?;
                }
                Self::remove_link(target)?;
                entries.remove(target_name).ok_or(Error::Io)?;
            }
            entries.rename_within(source_name, target_name)?;
            drop(target_directory_guard);
            Self::child_node(&source)?.touch_changed();
            self.touch_modified();
            return Ok(());
        }

        let source = {
            source_directory_data
                .contents
                .lock()
                .get(source_name)
                .cloned()
                .ok_or(Error::NotFound)?
        };
        Self::ensure_directory_move_is_acyclic(&source, target_directory)?;
        drop(source);

        let (mut source_entries, mut target_entries) =
            if source_directory.key().node < target_directory.key().node {
                (
                    source_directory_data.contents.lock(),
                    target_directory_data.contents.lock(),
                )
            } else {
                let target_entries = target_directory_data.contents.lock();
                let source_entries = source_directory_data.contents.lock();
                (source_entries, target_entries)
            };
        if self.links.load(Ordering::Acquire) == 0 || target_node.links.load(Ordering::Acquire) == 0
        {
            return Err(Error::NotFound);
        }
        let source = source_entries
            .get(source_name)
            .cloned()
            .ok_or(Error::NotFound)?;
        // The entry may have been replaced between the first check and the
        // locks above, so the vnode actually being moved is re-validated here.
        Self::ensure_directory_move_is_acyclic(&source, target_directory)?;
        let target = target_entries.get(target_name).cloned();
        Self::replace_target(target.as_ref(), &source)?;
        if target.as_ref() == Some(&source) {
            return Ok(());
        }
        let target_directory_guard = if target
            .as_ref()
            .is_some_and(|target| target.kind() == VnodeKind::Directory)
        {
            let guard = Self::child_node(target.as_ref().expect("tmpfs: missing target"))?
                .directory()?
                .contents
                .lock();
            if !guard.is_empty() {
                return Err(Error::NotEmpty);
            }
            Some(guard)
        } else {
            None
        };
        target_entries.ensure_insert_capacity()?;

        if let Some(target) = target.as_ref() {
            if target.kind() == VnodeKind::Directory {
                Self::release_directory_link(target_node)?;
            }
            Self::remove_link(target)?;
            target_entries.remove(target_name).ok_or(Error::Io)?;
        }
        let source = source_entries.remove(source_name).ok_or(Error::Io)?;
        target_entries.insert(target_name, source.clone())?;
        drop(target_directory_guard);

        if source.kind() == VnodeKind::Directory {
            let source_node = Self::child_node(&source)?;
            *source_node.directory()?.parent.lock() = target_directory.downgrade();
            Self::release_directory_link(self)?;
            target_node.links.fetch_add(1, Ordering::AcqRel);
        }
        Self::child_node(&source)?.touch_changed();
        self.touch_modified();
        target_node.touch_modified();
        Ok(())
    }

    fn read_at(&self, _vnode: &Vnode, offset: u64, sink: &mut IoSink<'_>) -> Result<usize> {
        let file = self.file()?.read();
        let size = self.size.load(Ordering::Acquire);
        if offset >= size || sink.is_empty() {
            return Ok(0);
        }
        let count = cmp::min(sink.len() as u64, size - offset) as usize;
        let mut window = sink.slice(0, count).map_err(Error::from)?;
        let read = file
            .object
            .read_into(offset, &mut window)
            .map_err(Error::from)?;
        drop(file);
        self.touch_accessed();
        Ok(read)
    }

    fn write_at(&self, _vnode: &Vnode, offset: u64, source: &IoSource<'_>) -> Result<usize> {
        if source.is_empty() {
            return Ok(0);
        }
        let mut file = self.file()?.write();
        self.write_locked(&mut file, offset, source)
    }

    fn append(&self, _vnode: &Vnode, source: &IoSource<'_>) -> Result<(usize, u64)> {
        let mut file = self.file()?.write();
        if source.is_empty() {
            return Ok((0, self.size.load(Ordering::Acquire)));
        }
        let offset = self.size.load(Ordering::Acquire);
        let written = self.write_locked(&mut file, offset, source)?;
        Ok((written, offset.saturating_add(written as u64)))
    }

    fn truncate(&self, _vnode: &Vnode, size: u64) -> Result<()> {
        let mut file = self.file()?.write();
        self.truncate_locked(&mut file, size)
    }

    fn begin_shared_write(&self) -> Result<Option<Arc<()>>> {
        let mut file = self.file()?.write();
        if let Some(writers) = file.shared_writers.upgrade() {
            return Ok(Some(writers));
        }
        self.clear_set_id();
        self.touch_changed();
        let writers = Arc::new(());
        file.shared_writers = Arc::downgrade(&writers);
        Ok(Some(writers))
    }

    fn read_executable(&self, vnode: &Vnode) -> Result<(VnodeAttr, Vec<u8>)> {
        let file = self.file()?.read();
        let attrs = self.getattr(vnode)?;
        let size = usize::try_from(attrs.size).map_err(|_| Error::FileTooLarge)?;
        let mut bytes = Vec::new();
        bytes
            .try_reserve_exact(size)
            .map_err(|_| Error::OutOfMemory)?;
        bytes.resize(size, 0);
        if file.object.read_at(0, &mut bytes).map_err(Error::from)? != size {
            return Err(Error::Io);
        }
        drop(file);
        self.touch_accessed();
        Ok((attrs, bytes))
    }

    fn memory_object(&self, _vnode: &Vnode) -> Result<Arc<VmObject>> {
        Ok(self.file()?.read().object.clone())
    }

    fn readlink(&self, _vnode: &Vnode) -> Result<Box<[u8]>> {
        match &self.data {
            TmpfsData::Symlink(object) => {
                let size = usize::try_from(self.size.load(Ordering::Acquire))
                    .map_err(|_| Error::FileTooLarge)?;
                let mut target = alloc::vec![0; size];
                let read = object.read_at(0, &mut target).map_err(Error::from)?;
                if read != size {
                    return Err(Error::Io);
                }
                self.touch_accessed();
                Ok(target.into_boxed_slice())
            }
            _ => Err(Error::InvalidArgument),
        }
    }

    fn readdir(
        &self,
        directory: &Vnode,
        cursor: u64,
        maximum: usize,
    ) -> Result<(Vec<DirEntry>, u64)> {
        let directory_data = self.directory()?;
        let mut entries = Vec::new();
        if maximum == 0 {
            return Ok((entries, cursor));
        }

        let mut next = cursor;
        if next == 0 && entries.len() < maximum {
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
                offset: 2,
            });
            next = 2;
        }

        let stored = directory_data.contents.lock();
        for (cookie, name) in stored.cookies.range(next.max(2)..) {
            if entries.len() == maximum {
                break;
            }
            let Some(vnode) = stored.get(name) else {
                return Err(Error::Io);
            };
            next = cookie.saturating_add(1);
            entries.push(DirEntry {
                name: name.clone(),
                key: vnode.key(),
                kind: vnode.kind(),
                offset: next,
            });
        }
        drop(stored);
        self.touch_accessed();
        Ok((entries, next))
    }
}

impl Drop for TmpfsNode {
    fn drop(&mut self) {
        if let Some(filesystem) = self.filesystem.upgrade() {
            filesystem.used_nodes.fetch_sub(1, Ordering::AcqRel);
        }
    }
}
