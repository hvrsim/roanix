//! Filesystem interface to native process containment, without resource controllers.
//!
//! The process subsystem owns the hierarchy independently of mounts. All views
//! share vnode identities. Each open control file tracks a byte snapshot and
//! last-observed generation so short reads and readiness checks stay coherent.

use alloc::{
    boxed::Box,
    collections::BTreeMap,
    format,
    sync::{Arc, Weak},
    vec::Vec,
};
use core::{
    any::Any,
    sync::atomic::{AtomicUsize, Ordering},
};

use super::{
    Error, OpenFlags, Result,
    io::read_snapshot,
    vnode::{
        CreateKind, DirEntry, FileSystem, FilesystemId, NodeId, Permissions, PollEvents, SetAttr,
        StatFs, Vnode, VnodeAttr, VnodeCache, VnodeKey, VnodeKind, VnodeOps,
    },
};
use crate::{
    mem::{IoSink, IoSource},
    proc::cgroup::{self, Group},
    sys::{
        event::EventSource,
        sync::{Mutex, Once},
    },
};

static FILESYSTEM: Once<Arc<Cgroupfs>> = Once::new();

/// All mounts expose the same hierarchy and vnode identities.
pub struct Cgroupfs {
    id: FilesystemId,
    root: Once<Vnode>,
    nodes: VnodeCache,
    next_reader: AtomicUsize,
    readers: Mutex<BTreeMap<usize, Arc<Mutex<Reader>>>>,
}

/// Byte snapshot and latest membership change acknowledged by this reader.
struct Reader {
    bytes: Option<Vec<u8>>,
    generation: u64,
}

/// Distinguishes cgroup directories from synthetic control files.
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u64)]
enum Kind {
    Directory,
    Procs,
    Events,
    Controllers,
    SubtreeControl,
    Type,
    Kill,
}

/// Retains a cgroup identity and selects its directory or control file view.
struct CgroupNode {
    filesystem: Weak<Cgroupfs>,
    group: Arc<Group>,
    kind: Kind,
}

impl Kind {
    /// Maps control files to regular vnodes and groups to directories.
    fn vnode_kind(self) -> VnodeKind {
        if self == Self::Directory {
            VnodeKind::Directory
        } else {
            VnodeKind::Regular
        }
    }

    /// Reports which control files accept writes.
    fn writable(self) -> bool {
        matches!(
            self,
            Self::Procs | Self::SubtreeControl | Self::Type | Self::Kill
        )
    }
}

/// Lists the controls exposed in a group in directory-cookie order.
fn controls(group: &Group) -> impl Iterator<Item = (&'static [u8], Kind)> {
    [
        (b"cgroup.procs".as_slice(), Kind::Procs),
        (b"cgroup.events", Kind::Events),
        (b"cgroup.controllers", Kind::Controllers),
        (b"cgroup.subtree_control", Kind::SubtreeControl),
        (b"cgroup.type", Kind::Type),
        (b"cgroup.kill", Kind::Kill),
    ]
    .into_iter()
    .filter(move |(_, kind)| !group.is_root() || !matches!(kind, Kind::Events | Kind::Kill))
}

/// Packs a group identifier and control-file tag into a vnode identifier.
fn identity(group: u64, kind: Kind) -> u64 {
    (group << 4) | kind as u64
}

impl Cgroupfs {
    /// Returns the persistent hierarchy, including memberships predating mount.
    pub fn global() -> Result<Arc<Self>> {
        if let Some(filesystem) = FILESYSTEM.get() {
            return Ok(filesystem.clone());
        }

        let filesystem = Arc::new(Self {
            id: FilesystemId::allocate(),
            root: Once::new(),
            nodes: VnodeCache::new(),
            next_reader: AtomicUsize::new(1),
            readers: Mutex::new(BTreeMap::new()),
        });
        let root = filesystem.node(cgroup::root(), Kind::Directory)?;
        filesystem.root.call_once(|| root);

        Ok(FILESYSTEM.call_once(|| filesystem).clone())
    }

    /// Finds or creates the active vnode for one group entry.
    fn node(self: &Arc<Self>, group: Arc<Group>, kind: Kind) -> Result<Vnode> {
        let id = identity(group.id, kind);
        self.nodes.get_or_create(id, || {
            Ok(Vnode::new(
                VnodeKey {
                    filesystem: self.id,
                    node: NodeId::new(id),
                },
                kind.vnode_kind(),
                Box::new(CgroupNode {
                    filesystem: Arc::downgrade(self),
                    group,
                    kind,
                }),
            ))
        })
    }
}

impl FileSystem for Cgroupfs {
    /// Returns the filesystem identity used in vnode keys.
    fn id(&self) -> FilesystemId {
        self.id
    }

    /// Returns the filesystem type reported in the mount table.
    fn name(&self) -> &str {
        "cgroup2"
    }

    /// Pins the root vnode created during filesystem initialization.
    fn root(&self) -> Vnode {
        self.root
            .get()
            .cloned()
            .expect("cgroupfs: root initialized")
    }

    /// Reports the filesystem type and page-sized allocation unit.
    fn statfs(&self) -> StatFs {
        StatFs {
            filesystem_type: 0x63677270,
            block_size: crate::mem::PAGE_SIZE,
            ..StatFs::default()
        }
    }
}

/// Called after membership changes, outside the cgroup tree lock.
pub(crate) fn notify_population(group: u64) {
    if let Some(filesystem) = FILESYSTEM.get() {
        crate::proc::inotify::notify(
            VnodeKey {
                filesystem: filesystem.id,
                node: NodeId::new(identity(group, Kind::Events)),
            },
            crate::proc::inotify::IN_MODIFY,
            0,
            None,
        );
    }
}

impl CgroupNode {
    /// Pins the hierarchy while building or accessing a node.
    fn filesystem(&self) -> Result<Arc<Cgroupfs>> {
        self.filesystem.upgrade().ok_or(Error::Io)
    }

    /// Pins one open control file's snapshot without keeping the reader map locked.
    fn reader(&self, context: usize) -> Result<Arc<Mutex<Reader>>> {
        self.filesystem()?
            .readers
            .lock()
            .get(&context)
            .cloned()
            .ok_or(Error::BadFileDescriptor)
    }

    /// Samples the current membership or synthesizes a control file's contents.
    fn contents(&self) -> Result<Vec<u8>> {
        self.group.ensure_exists()?;

        match self.kind {
            Kind::Procs => cgroup::members(self.group.id),
            Kind::Events => Ok(format!(
                "populated {}\n",
                u8::from(cgroup::population(self.group.id)?)
            )
            .into_bytes()),
            Kind::Controllers | Kind::SubtreeControl => Ok(Vec::new()),
            Kind::Type => Ok(b"domain\n".to_vec()),
            Kind::Directory => Err(Error::IsDirectory),
            Kind::Kill => Err(Error::PermissionDenied),
        }
    }
}

impl VnodeOps for CgroupNode {
    /// Exposes the private node type for checked downcasts.
    fn as_any(&self) -> &dyn Any {
        self
    }

    /// Bypasses the name cache because the cgroup hierarchy owns name lifetimes.
    fn cache_names(&self) -> bool {
        false
    }

    /// Reports control-file permissions or the current directory mode.
    fn getattr(&self, vnode: &Vnode) -> Result<VnodeAttr> {
        self.group.ensure_exists()?;

        Ok(VnodeAttr {
            uid: 0,
            gid: 0,
            key: vnode.key(),
            kind: self.kind.vnode_kind(),
            size: 0,
            links: if self.kind == Kind::Directory { 2 } else { 1 },
            mode: if self.kind == Kind::Directory {
                cgroup::mode(self.group.id)?
            } else if self.kind == Kind::Kill {
                0o200
            } else if self.kind.writable() {
                0o644
            } else {
                0o444
            },
            accessed_ns: 0,
            modified_ns: 0,
            changed_ns: 0,
        })
    }

    /// Updates the mode of a live group directory.
    fn setattr(&self, _vnode: &Vnode, attr: SetAttr) -> Result<()> {
        self.group.ensure_exists()?;

        if attr.size.is_some()
            || attr.uid.is_some()
            || attr.gid.is_some()
            || attr.accessed_ns.is_some()
            || attr.modified_ns.is_some()
        {
            return Err(Error::Unsupported);
        }

        if let Some(mode) = attr.mode {
            if self.kind != Kind::Directory {
                return Err(Error::Unsupported);
            }
            cgroup::set_mode(self.group.id, mode)?;
        }

        Ok(())
    }

    /// Allocates a control-file snapshot context after checking the requested access.
    fn open(&self, _vnode: &Vnode, flags: u32) -> Result<usize> {
        self.group.ensure_exists()?;
        let flags = OpenFlags::from_bits_retain(flags);

        if flags.contains(OpenFlags::WRITE) && !self.kind.writable()
            || flags.contains(OpenFlags::READ) && self.kind == Kind::Kill
        {
            return Err(Error::PermissionDenied);
        }

        let filesystem = self.filesystem()?;
        let context = filesystem
            .next_reader
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |id| id.checked_add(1))
            .map_err(|_| Error::NoSpace)?;
        filesystem.readers.lock().insert(
            context,
            Arc::new(Mutex::new(Reader {
                bytes: None,
                generation: self.group.generation.load(Ordering::Acquire),
            })),
        );

        Ok(context)
    }

    /// Releases the snapshot owned by this open description.
    fn close(&self, _vnode: &Vnode, context: usize, _flags: u32) {
        if let Ok(filesystem) = self.filesystem() {
            filesystem.readers.lock().remove(&context);
        }
    }

    /// Resolves a synthetic control name or an actual child group.
    fn lookup(&self, _directory: &Vnode, name: &[u8]) -> Result<Vnode> {
        self.group.ensure_exists()?;

        if self.kind != Kind::Directory {
            return Err(Error::NotDirectory);
        }

        let filesystem = self.filesystem()?;

        if let Some((_, kind)) = controls(&self.group).find(|(control, _)| *control == name) {
            return filesystem.node(self.group.clone(), kind);
        }
        filesystem.node(cgroup::lookup(self.group.id, name)?, Kind::Directory)
    }

    /// Finds the parent group in the authoritative cgroup hierarchy.
    fn parent(&self, _directory: &Vnode) -> Result<Vnode> {
        if self.kind != Kind::Directory {
            return Err(Error::NotDirectory);
        }

        self.filesystem()?
            .node(cgroup::parent(self.group.id)?, Kind::Directory)
    }

    /// Creates a group directory after excluding reserved control names.
    fn create(
        &self,
        _directory: &Vnode,
        name: &[u8],
        kind: CreateKind,
        permissions: Permissions,
    ) -> Result<Vnode> {
        if self.kind != Kind::Directory {
            return Err(Error::NotDirectory);
        }

        if controls(&self.group).any(|(control, _)| control == name) {
            return Err(Error::AlreadyExists);
        }

        if kind != CreateKind::Directory || name.starts_with(b"cgroup.") {
            return Err(Error::PermissionDenied);
        }

        self.filesystem()?.node(
            cgroup::create(self.group.id, name, permissions.mode)?,
            Kind::Directory,
        )
    }

    /// Removes an empty child group through the cgroup hierarchy.
    fn unlink(&self, _directory: &Vnode, name: &[u8], directory_only: bool) -> Result<()> {
        if self.kind != Kind::Directory {
            return Err(Error::NotDirectory);
        }

        if !directory_only {
            return Err(Error::PermissionDenied);
        }

        if controls(&self.group).any(|(control, _)| control == name) {
            return Err(Error::NotDirectory);
        }
        cgroup::remove(self.group.id, name)
    }

    /// Enumerates controls and groups using stable group identifiers as cookies.
    fn readdir(
        &self,
        _directory: &Vnode,
        cursor: u64,
        maximum: usize,
    ) -> Result<(Vec<DirEntry>, u64)> {
        if self.kind != Kind::Directory {
            return Err(Error::NotDirectory);
        }

        self.group.ensure_exists()?;
        let filesystem = self.filesystem()?.id;
        let mut output = Vec::new();
        let mut next = cursor;
        let mut append = |name: &[u8], group, kind: Kind, cookie| {
            if cookie > cursor {
                output.push(DirEntry {
                    name: name.into(),
                    key: VnodeKey {
                        filesystem,
                        node: NodeId::new(identity(group, kind)),
                    },
                    kind: kind.vnode_kind(),
                    offset: cookie,
                });
                next = cookie;
            }
            output.len() < maximum
        };

        if maximum == 0 {
            return Ok((output, next));
        }

        if !append(b".", self.group.id, Kind::Directory, 1)
            || !append(b"..", cgroup::parent(self.group.id)?.id, Kind::Directory, 2)
        {
            return Ok((output, next));
        }

        for (name, kind) in controls(&self.group) {
            if !append(name, self.group.id, kind, kind as u64 + 3) {
                return Ok((output, next));
            }
        }

        // Group IDs are monotonic. This ordering keeps the cursor valid
        // across sibling creation and removal.
        let mut children = cgroup::children(self.group.id)?;
        children.sort_unstable_by_key(|(_, group)| group.id);

        for (name, group) in children {
            if !append(&name, group.id, Kind::Directory, group.id + 16) {
                break;
            }
        }

        Ok((output, next))
    }

    /// Reads the open snapshot and acknowledges a generation after successful delivery.
    fn read_at_with_flags(
        &self,
        _vnode: &Vnode,
        context: usize,
        offset: u64,
        sink: &mut IoSink<'_>,
        _flags: u32,
    ) -> Result<usize> {
        self.group.ensure_exists()?;

        if sink.is_empty() {
            return Ok(0);
        }

        let reader = self.reader(context)?;
        let mut reader = reader.lock();

        if offset == 0 || reader.bytes.is_none() {
            // Sample generation before contents so a concurrent change
            // cannot be acknowledged by an older snapshot.
            let generation = self.group.generation.load(Ordering::Acquire);
            let bytes = self.contents()?;
            let count = read_snapshot(&bytes, offset, sink)?;
            reader.bytes = Some(bytes);
            reader.generation = generation;
            return Ok(count);
        }
        read_snapshot(reader.bytes.as_deref().unwrap_or_default(), offset, sink)
    }

    /// Parses and validates a complete control-file request before applying it.
    fn write_at(&self, _vnode: &Vnode, _offset: u64, source: &IoSource<'_>) -> Result<usize> {
        self.group.ensure_exists()?;

        if !self.kind.writable() {
            return Err(Error::PermissionDenied);
        }

        if source.len() > 4096 {
            return Err(Error::InvalidArgument);
        }

        let mut bytes = alloc::vec![0; source.len()];
        source
            .load(0, &mut bytes)
            .map_err(|_| Error::InvalidArgument)?;
        let bytes = bytes.trim_ascii();

        match self.kind {
            Kind::Procs => {
                if bytes.is_empty() {
                    return Err(Error::InvalidArgument);
                }

                let pid = bytes.iter().try_fold(0usize, |pid, digit| {
                    if !digit.is_ascii_digit() {
                        return Err(Error::InvalidArgument);
                    }
                    pid.checked_mul(10)
                        .and_then(|pid| pid.checked_add(usize::from(digit - b'0')))
                        .ok_or(Error::InvalidArgument)
                })?;

                let pid = if pid == 0 {
                    crate::proc::current().ok_or(Error::NotFound)?.pid()
                } else {
                    pid
                };
                cgroup::migrate(pid, self.group.id)?;
            }
            Kind::Kill if bytes == b"1" => cgroup::kill(self.group.id)?,
            Kind::SubtreeControl if bytes.is_empty() => (),
            // No controllers or threaded domains are implemented. Never
            // accept a request that claims to have enabled one.
            Kind::SubtreeControl | Kind::Type => return Err(Error::Unsupported),
            _ => return Err(Error::InvalidArgument),
        }

        Ok(source.len())
    }

    /// Accepts a zero-length truncate of a writable synthetic control.
    fn truncate(&self, _vnode: &Vnode, size: u64) -> Result<()> {
        self.group.ensure_exists()?;

        if self.kind.writable() && size == 0 {
            Ok(())
        } else {
            Err(Error::Unsupported)
        }
    }

    /// Reports permitted transfers and changes since the last control-file snapshot.
    fn poll(
        &self,
        _vnode: &Vnode,
        context: usize,
        _offset: u64,
        requested: PollEvents,
        flags: u32,
    ) -> Result<PollEvents> {
        if self.group.ensure_exists().is_err() {
            return Ok(PollEvents::ERR | PollEvents::HUP);
        }

        let mut ready = PollEvents::empty();
        let flags = OpenFlags::from_bits_retain(flags);

        if flags.contains(OpenFlags::READ) {
            ready |= requested & (PollEvents::IN | PollEvents::RDNORM);
        }

        if flags.contains(OpenFlags::WRITE) {
            ready |= requested & (PollEvents::OUT | PollEvents::WRNORM);
        }

        if self.kind == Kind::Events
            && self.reader(context)?.lock().generation
                != self.group.generation.load(Ordering::Acquire)
        {
            ready |= (requested & PollEvents::PRI) | PollEvents::ERR;
        }

        Ok(ready)
    }

    /// Adds the group event that signals membership changes or removal.
    fn poll_events<'a>(
        &'a self,
        _vnode: &Vnode,
        _context: usize,
        _events: PollEvents,
        output: &mut Vec<EventSource<'a>>,
    ) -> bool {
        output.push(self.group.event.clone().into());
        true
    }
}
