//! Read-only views of live process and mount-namespace state.
//!
//! Directory names are deliberately uncached: process exit, descriptor reuse,
//! and fork happen outside VFS namespace mutations. Regular files snapshot on
//! open, so short reads cannot splice together different registry generations.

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
    Error, OpenFlags, PollEvents, Result,
    io::read_snapshot,
    vnode::{
        CreateKind, DirEntry, FileSystem, FilesystemId, NodeId, Permissions, SetAttr, StatFs,
        Vnode, VnodeAttr, VnodeCache, VnodeKey, VnodeKind, VnodeOps,
    },
};
use crate::{
    mem::{IoSink, IoSource},
    proc::{self, Descriptor},
    sys::{
        event::EventSource,
        sync::{Mutex, Once},
    },
};

/// Generates one UUID for this boot, independent of the mounted procfs instance.
fn boot_id() -> &'static [u8; 37] {
    static BOOT_ID: Once<[u8; 37]> = Once::new();
    BOOT_ID.call_once(|| {
        let mut bytes = [0; 16];
        crate::sys::random::fill_bytes(&mut bytes);
        bytes[6] = (bytes[6] & 0x0f) | 0x40;
        bytes[8] = (bytes[8] & 0x3f) | 0x80;

        let hex = b"0123456789abcdef";
        let mut uuid = *b"00000000-0000-0000-0000-000000000000\n";
        let mut digits = uuid.iter_mut().filter(|byte| **byte == b'0');
        for byte in bytes {
            *digits.next().unwrap() = hex[usize::from(byte >> 4)];
            *digits.next().unwrap() = hex[usize::from(byte & 0xf)];
        }
        uuid
    })
}

/// A procfs instance in the global process and mount namespaces.
pub struct Procfs {
    id: FilesystemId,
    root: Once<Vnode>,
    nodes: VnodeCache,
    next_reader: AtomicUsize,
    readers: Mutex<BTreeMap<usize, Arc<[u8]>>>,
}

/// Selects a synthetic entry and the process or descriptor it describes.
#[derive(Clone, Copy)]
enum Node {
    Root,
    SelfLink,
    MountsLink,
    Filesystems,
    Cgroups,
    Cmdline,
    Sys,
    SysKernel,
    SysKernelRandom,
    BootId,
    Process(usize),
    ProcessCmdline(usize),
    Executable(usize),
    Status(usize),
    Cgroup(usize),
    MountInfo(usize),
    Mounts(usize),
    Fds(usize),
    FdInfo(usize),
    FdLink(usize, i32),
    DescriptorInfo(usize, i32),
}

/// Identifies one vnode in a procfs view of the live process registry.
struct ProcNode {
    filesystem: Weak<Procfs>,
    node: Node,
}

impl Node {
    /// Encodes a synthetic entry into a stable inode number for its process.
    fn identity(self) -> Result<u64> {
        let (pid, tag) = match self {
            Self::Root => (0, 1),
            Self::SelfLink => (0, 2),
            Self::MountsLink => (0, 3),
            Self::Filesystems => (0, 4),
            Self::Cgroups => (0, 5),
            Self::Cmdline => (0, 6),
            Self::Sys => (0, 7),
            Self::SysKernel => (0, 8),
            Self::SysKernelRandom => (0, 9),
            Self::BootId => (0, 10),
            Self::Process(pid) => (pid, 1),
            Self::ProcessCmdline(pid) => (pid, 9),
            Self::Executable(pid) => (pid, 8),
            Self::Status(pid) => (pid, 2),
            Self::Cgroup(pid) => (pid, 7),
            Self::MountInfo(pid) => (pid, 3),
            Self::Mounts(pid) => (pid, 4),
            Self::Fds(pid) => (pid, 5),
            Self::FdInfo(pid) => (pid, 6),
            Self::FdLink(pid, fd) => (pid, 0x10000 + fd as u64),
            Self::DescriptorInfo(pid, fd) => (pid, 0x20000 + fd as u64),
        };

        // The descriptor table is bounded by proc::MAX_FILES (1024), so
        // the two descriptor tag ranges remain disjoint within each PID.
        let pid = u32::try_from(pid).map_err(|_| Error::NoSpace)?;

        Ok((u64::from(pid) << 32) | tag)
    }

    /// Classifies directories, generated regular files, and symbolic links.
    fn kind(self) -> VnodeKind {
        match self {
            Self::Root
            | Self::Sys
            | Self::SysKernel
            | Self::SysKernelRandom
            | Self::Process(_)
            | Self::Fds(_)
            | Self::FdInfo(_) => VnodeKind::Directory,
            Self::SelfLink | Self::MountsLink | Self::Executable(_) | Self::FdLink(..) => {
                VnodeKind::Symlink
            }
            _ => VnodeKind::Regular,
        }
    }

    /// Returns the logical parent for nodes which are directories.
    fn parent(self) -> Result<Self> {
        match self {
            Self::Root | Self::Sys | Self::Process(_) => Ok(Self::Root),
            Self::SysKernel => Ok(Self::Sys),
            Self::SysKernelRandom => Ok(Self::SysKernel),
            Self::Fds(pid) | Self::FdInfo(pid) => Ok(Self::Process(pid)),
            _ => Err(Error::NotDirectory),
        }
    }

    /// Returns the process number for a process-specific entry.
    fn process(self) -> Option<usize> {
        match self {
            Self::Process(pid)
            | Self::ProcessCmdline(pid)
            | Self::Executable(pid)
            | Self::Status(pid)
            | Self::Cgroup(pid)
            | Self::MountInfo(pid)
            | Self::Mounts(pid)
            | Self::Fds(pid)
            | Self::FdInfo(pid)
            | Self::FdLink(pid, _)
            | Self::DescriptorInfo(pid, _) => Some(pid),
            _ => None,
        }
    }
}

impl Procfs {
    /// Creates a non-owning view of the current process registry.
    pub fn new() -> Result<Arc<Self>> {
        let filesystem = Arc::new(Self {
            id: FilesystemId::allocate(),
            root: Once::new(),
            nodes: VnodeCache::new(),
            next_reader: AtomicUsize::new(1),
            readers: Mutex::new(BTreeMap::new()),
        });
        let root = filesystem.node(Node::Root)?;
        filesystem.root.call_once(|| root);

        Ok(filesystem)
    }

    /// Builds or retrieves the vnode for a synthetic procfs entry.
    fn node(self: &Arc<Self>, node: Node) -> Result<Vnode> {
        let id = node.identity()?;
        self.nodes.get_or_create(id, || {
            Ok(Vnode::new(
                VnodeKey {
                    filesystem: self.id,
                    node: NodeId::new(id),
                },
                node.kind(),
                Box::new(ProcNode {
                    filesystem: Arc::downgrade(self),
                    node,
                }),
            ))
        })
    }
}

impl FileSystem for Procfs {
    /// Returns the filesystem identity used in vnode keys.
    fn id(&self) -> FilesystemId {
        self.id
    }

    /// Returns the filesystem type reported in the mount table.
    fn name(&self) -> &str {
        "proc"
    }

    /// Pins the root vnode created during filesystem initialization.
    fn root(&self) -> Vnode {
        self.root.get().cloned().expect("procfs: root initialized")
    }

    /// Reports that this volume is mounted read-only.
    fn read_only(&self) -> bool {
        true
    }

    /// Reports the procfs type and page-sized allocation unit.
    fn statfs(&self) -> StatFs {
        StatFs {
            filesystem_type: 0x9fa0,
            block_size: crate::mem::PAGE_SIZE,
            ..StatFs::default()
        }
    }
}

impl ProcNode {
    /// Pins the procfs instance during a vnode operation.
    fn filesystem(&self) -> Result<Arc<Procfs>> {
        self.filesystem.upgrade().ok_or(Error::Io)
    }

    /// Checks access to sensitive process data while the target credentials are stable.
    fn inspect<T>(
        &self,
        process: &proc::Process,
        operation: impl FnOnce() -> Result<T>,
    ) -> Result<T> {
        if matches!(
            self.node,
            Node::ProcessCmdline(_)
                | Node::Executable(_)
                | Node::Fds(_)
                | Node::FdInfo(_)
                | Node::FdLink(..)
                | Node::DescriptorInfo(..)
        ) && let Some(caller) = proc::current()
            && caller.pid() != process.pid()
        {
            let caller = caller.credentials();
            return process.with_credentials(|target| {
                if caller.may_inspect(target) {
                    operation()
                } else {
                    Err(Error::PermissionDenied)
                }
            });
        }
        operation()
    }

    /// Checks that the process and any referenced executable or descriptor still exist.
    fn ensure_exists(&self) -> Result<()> {
        if let Some(pid) = self.node.process() {
            let process = proc::find(pid).ok_or(Error::NotFound)?;
            self.inspect(&process, || {
                if let Node::FdLink(_, fd) | Node::DescriptorInfo(_, fd) = self.node {
                    process.with_descriptor(fd, |_| ()).ok_or(Error::NotFound)?;
                }

                if matches!(self.node, Node::Executable(_)) && !process.has_executable() {
                    return Err(Error::NotFound);
                }

                Ok(())
            })?;
        }

        Ok(())
    }

    /// Builds a byte snapshot of the selected process or namespace information.
    fn contents(&self) -> Result<Arc<[u8]>> {
        self.ensure_exists()?;
        let bytes = match self.node {
            Node::BootId => Ok(boot_id().to_vec()),
            Node::Cmdline => {
                let mut bytes = crate::sys::cmdline::get().to_vec();
                bytes.push(b'\n');

                Ok(bytes)
            }
            Node::ProcessCmdline(pid) => {
                let process = proc::find(pid).ok_or(Error::NotFound)?;
                return self.inspect(&process, || Ok(process.command_line().unwrap_or_default()));
            }
            Node::Filesystems => Ok(
                b"nodev\ttmpfs\nnodev\tdevfs\nnodev\tproc\nnodev\tsysfs\nnodev\tcgroup2\n\text4\n\tvfat\n"
                    .to_vec(),
            ),
            // The native kernel currently has no cgroup controllers.
            Node::Cgroups => Ok(b"#subsys_name\thierarchy\tnum_cgroups\tenabled\n".to_vec()),
            Node::Cgroup(pid) => proc::cgroup::process_path(pid),
            Node::MountInfo(_) => super::vfs::proc_mounts(true),
            Node::Mounts(_) => super::vfs::proc_mounts(false),
            Node::Status(pid) => {
                let process = proc::find(pid).ok_or(Error::NotFound)?;
                let credentials = process.credentials();
                let u = credentials.users;
                let g = credentials.groups;
                let mut status = format!(
                    "Tgid:\t{pid}\nPid:\t{pid}\nPPid:\t{}\nUid:\t{}\t{}\t{}\t{}\nGid:\t{}\t{}\t{}\t{}\nGroups:\t",
                    process.parent_pid(), u.real, u.effective, u.saved, u.effective,
                    g.real, g.effective, g.saved, g.effective,
                );
                use core::fmt::Write as _;

                for gid in credentials.supplementary() {
                    let _ = write!(status, "{gid} ");
                }

                let _ = writeln!(status, "\nThreads:\t{}", process.thread_count());

                Ok(status.into_bytes())
            }
            Node::DescriptorInfo(pid, fd) => {
                let process = proc::find(pid).ok_or(Error::NotFound)?;
                let (descriptor, close_on_exec) =
                    self.inspect(&process, || process.descriptor_info(fd).ok_or(Error::NotFound))?;
                let flags = super::syscall::descriptor_open_flags(&descriptor, close_on_exec);
                let mut bytes = format!(
                    "pos:\t{}\nflags:\t{flags:o}\n",
                    match &descriptor {
                        Descriptor::File(file) => file.position(),
                        _ => 0,
                    }
                )
                .into_bytes();

                if let Descriptor::File(file) = descriptor {
                    bytes.extend_from_slice(
                        format!(
                            "mnt_id:\t{}\nino:\t{}\n",
                            file.path_anchor().mount_id(),
                            file.vnode().key().node.get()
                        )
                        .as_bytes(),
                    );
                }

                Ok(bytes)
            }
            _ => Err(Error::InvalidArgument),
        }?;

        Ok(bytes.into())
    }

    /// Visits visible children after the cursor, stopping when the batch is full.
    fn visit_children(
        &self,
        cursor: u64,
        mut visit: impl FnMut(&[u8], Node, u64) -> Result<bool>,
    ) -> Result<()> {
        let fixed: &[(&[u8], Node)] = match self.node {
            Node::Root => &[
                (b"cmdline", Node::Cmdline),
                (b"self", Node::SelfLink),
                (b"mounts", Node::MountsLink),
                (b"filesystems", Node::Filesystems),
                (b"cgroups", Node::Cgroups),
                (b"sys", Node::Sys),
            ],
            Node::Sys => &[(b"kernel", Node::SysKernel)],
            Node::SysKernel => &[(b"random", Node::SysKernelRandom)],
            Node::SysKernelRandom => &[(b"boot_id", Node::BootId)],
            Node::Process(pid) => &[
                (b"status", Node::Status(pid)),
                (b"cgroup", Node::Cgroup(pid)),
                (b"mountinfo", Node::MountInfo(pid)),
                (b"mounts", Node::Mounts(pid)),
                (b"fd", Node::Fds(pid)),
                (b"fdinfo", Node::FdInfo(pid)),
                (b"cmdline", Node::ProcessCmdline(pid)),
            ],
            Node::Fds(_) | Node::FdInfo(_) => &[],
            _ => return Err(Error::NotDirectory),
        };

        for (index, &(name, node)) in fixed.iter().enumerate() {
            let cookie = index as u64 + 3;

            if cookie > cursor && !visit(name, node, cookie)? {
                return Ok(());
            }
        }

        match self.node {
            Node::Root => {
                for pid in proc::process_ids() {
                    let cookie = pid as u64 + 32;

                    if cookie > cursor
                        && !visit(format!("{pid}").as_bytes(), Node::Process(pid), cookie)?
                    {
                        break;
                    }
                }
            }
            Node::Process(pid) => {
                let cookie = fixed.len() as u64 + 3;

                if cookie > cursor
                    && proc::find(pid)
                        .filter(|process| process.has_executable())
                        .is_some()
                {
                    visit(b"exe", Node::Executable(pid), cookie)?;
                }
            }
            Node::Fds(pid) | Node::FdInfo(pid) => {
                let process = proc::find(pid).ok_or(Error::NotFound)?;
                let links = matches!(self.node, Node::Fds(_));

                for fd in process.descriptor_numbers() {
                    let cookie = fd as u64 + 3;

                    if cookie <= cursor {
                        continue;
                    }

                    let node = if links {
                        Node::FdLink(pid, fd)
                    } else {
                        Node::DescriptorInfo(pid, fd)
                    };

                    if !visit(format!("{fd}").as_bytes(), node, cookie)? {
                        break;
                    }
                }
            }
            _ => {}
        }

        Ok(())
    }
}

impl VnodeOps for ProcNode {
    /// Exposes the private node type for checked downcasts.
    fn as_any(&self) -> &dyn Any {
        self
    }

    /// Bypasses caching for process and descriptor names that can change independently.
    fn cache_names(&self) -> bool {
        false
    }

    /// Reports a synthetic entry's type and permissions after checking its lifetime.
    fn getattr(&self, vnode: &Vnode) -> Result<VnodeAttr> {
        self.ensure_exists()?;
        let kind = self.node.kind();

        Ok(VnodeAttr {
            uid: 0,
            gid: 0,
            key: vnode.key(),
            kind,
            size: 0,
            links: if kind == VnodeKind::Directory { 2 } else { 1 },
            mode: match kind {
                VnodeKind::Directory => 0o555,
                VnodeKind::Symlink => 0o777,
                _ => 0o444,
            },
            accessed_ns: 0,
            modified_ns: 0,
            changed_ns: 0,
        })
    }

    /// Snapshots a regular file or accepts a directory open without a reader context.
    fn open(&self, _vnode: &Vnode, flags: u32) -> Result<usize> {
        if OpenFlags::from_bits_retain(flags).contains(OpenFlags::WRITE) {
            return Err(Error::ReadOnly);
        }

        if self.node.kind() == VnodeKind::Directory {
            self.ensure_exists()?;
            return Ok(0);
        }

        let contents = self.contents()?;
        let filesystem = self.filesystem()?;
        let id = filesystem
            .next_reader
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |id| id.checked_add(1))
            .map_err(|_| Error::NoSpace)?;
        filesystem.readers.lock().insert(id, contents);

        Ok(id)
    }

    /// Discards a regular file's per-open snapshot.
    fn close(&self, _vnode: &Vnode, context: usize, _flags: u32) {
        if context != 0
            && let Ok(filesystem) = self.filesystem()
        {
            filesystem.readers.lock().remove(&context);
        }
    }

    /// Registers namespace change events for open mount-table snapshots.
    fn poll_events<'a>(
        &'a self,
        _vnode: &Vnode,
        _context: usize,
        events: PollEvents,
        output: &mut Vec<EventSource<'a>>,
    ) -> bool {
        if !matches!(self.node, Node::MountInfo(_) | Node::Mounts(_)) {
            return false;
        }

        // These snapshot files stay readable. Namespace notifications supply
        // fresh readiness epochs for libmount's edge-triggered monitor.
        if events.intersects(PollEvents::IN | PollEvents::RDNORM) {
            output.push(super::vfs::mount_changed().into());
        }
        true
    }

    /// Resolves a process, descriptor, or synthetic name within this directory.
    fn lookup(&self, _directory: &Vnode, name: &[u8]) -> Result<Vnode> {
        self.ensure_exists()?;
        let node = match self.node {
            Node::Root => match name {
                b"cmdline" => Node::Cmdline,
                b"self" => Node::SelfLink,
                b"mounts" => Node::MountsLink,
                b"filesystems" => Node::Filesystems,
                b"cgroups" => Node::Cgroups,
                b"sys" => Node::Sys,
                _ => {
                    let pid = decimal(name)?;
                    proc::find(pid).ok_or(Error::NotFound)?;
                    Node::Process(pid)
                }
            },
            Node::Sys if name == b"kernel" => Node::SysKernel,
            Node::SysKernel if name == b"random" => Node::SysKernelRandom,
            Node::SysKernelRandom if name == b"boot_id" => Node::BootId,
            Node::Sys | Node::SysKernel | Node::SysKernelRandom => return Err(Error::NotFound),
            Node::Process(pid) => match name {
                b"cmdline" => Node::ProcessCmdline(pid),
                b"exe" => {
                    proc::find(pid)
                        .filter(|process| process.has_executable())
                        .ok_or(Error::NotFound)?;
                    Node::Executable(pid)
                }
                b"status" => Node::Status(pid),
                b"cgroup" => Node::Cgroup(pid),
                b"mountinfo" => Node::MountInfo(pid),
                b"mounts" => Node::Mounts(pid),
                b"fd" => Node::Fds(pid),
                b"fdinfo" => Node::FdInfo(pid),
                _ => return Err(Error::NotFound),
            },
            Node::Fds(pid) | Node::FdInfo(pid) => {
                let fd = i32::try_from(decimal(name)?).map_err(|_| Error::NotFound)?;
                proc::find(pid)
                    .and_then(|process| process.with_descriptor(fd, |_| ()))
                    .ok_or(Error::NotFound)?;
                if matches!(self.node, Node::Fds(_)) {
                    Node::FdLink(pid, fd)
                } else {
                    Node::DescriptorInfo(pid, fd)
                }
            }
            _ => return Err(Error::NotDirectory),
        };

        self.filesystem()?.node(node)
    }

    /// Resolves the logical parent of a live procfs directory.
    fn parent(&self, _directory: &Vnode) -> Result<Vnode> {
        self.ensure_exists()?;
        self.filesystem()?.node(self.node.parent()?)
    }

    /// Builds dirent identities directly without constructing transient vnodes.
    fn readdir(
        &self,
        _directory: &Vnode,
        cursor: u64,
        maximum: usize,
    ) -> Result<(Vec<DirEntry>, u64)> {
        self.ensure_exists()?;
        let filesystem = self.filesystem()?.id;
        let mut output = Vec::new();
        let mut next = cursor;

        if maximum == 0 {
            return Ok((output, next));
        }

        let mut append = |name: &[u8], node: Node, cookie| {
            if cookie > cursor {
                output.push(DirEntry {
                    name: name.into(),
                    key: VnodeKey {
                        filesystem,
                        node: NodeId::new(node.identity()?),
                    },
                    kind: node.kind(),
                    offset: cookie,
                });
                next = cookie;
            }

            Ok(output.len() < maximum)
        };

        if append(b".", self.node, 1)? && append(b"..", self.node.parent()?, 2)? {
            self.visit_children(cursor, append)?;
        }

        Ok((output, next))
    }

    /// Reads a newly generated snapshot without an open descriptor.
    fn read_at(&self, _vnode: &Vnode, offset: u64, sink: &mut IoSink<'_>) -> Result<usize> {
        read_snapshot(&self.contents()?, offset, sink)
    }

    /// Reads the immutable snapshot associated with an open description.
    fn read_at_with_flags(
        &self,
        _vnode: &Vnode,
        context: usize,
        offset: u64,
        sink: &mut IoSink<'_>,
        _flags: u32,
    ) -> Result<usize> {
        if self.node.kind() == VnodeKind::Directory {
            return Err(Error::IsDirectory);
        }

        let filesystem = self.filesystem()?;
        let bytes = filesystem
            .readers
            .lock()
            .get(&context)
            .cloned()
            .ok_or(Error::BadFileDescriptor)?;
        read_snapshot(&bytes, offset, sink)
    }

    /// Copies a retained anchor without risking an open-description drop
    /// while the VFS holds the topology gate.
    fn path_link(&self, _vnode: &Vnode) -> Result<Option<super::vfs::PathAnchor>> {
        match self.node {
            Node::Executable(pid) => {
                let process = proc::find(pid).ok_or(Error::NotFound)?;
                self.inspect(&process, || {
                    process.executable_anchor().map(Some).ok_or(Error::NotFound)
                })
            }
            Node::FdLink(pid, fd) => {
                let process = proc::find(pid).ok_or(Error::NotFound)?;
                self.inspect(&process, || {
                    process
                        .with_descriptor(fd, |descriptor| match descriptor {
                            Descriptor::File(file) => Ok(Some(file.path_anchor())),
                            _ => Err(Error::Unsupported),
                        })
                        .ok_or(Error::NotFound)?
                })
            }
            _ => Ok(None),
        }
    }

    /// Renders a declarative target or the path retained by an open description.
    fn readlink(&self, vnode: &Vnode) -> Result<Box<[u8]>> {
        match self.node {
            Node::SelfLink => Ok(format!("{}", proc::current().ok_or(Error::NotFound)?.pid())
                .into_bytes()
                .into_boxed_slice()),
            Node::MountsLink => Ok(b"self/mounts".to_vec().into_boxed_slice()),
            Node::Executable(_) | Node::FdLink(..) => {
                let anchor = self.path_link(vnode)?.ok_or(Error::NotFound)?;

                Ok(super::vfs::proc_path(anchor)?.into_boxed_slice())
            }
            _ => Err(Error::InvalidArgument),
        }
    }

    /// Rejects creation on the read-only procfs view.
    fn create(
        &self,
        _directory: &Vnode,
        _name: &[u8],
        _kind: CreateKind,
        _permissions: Permissions,
    ) -> Result<Vnode> {
        Err(Error::ReadOnly)
    }

    /// Rejects permission and ownership changes to synthetic metadata.
    fn setattr(&self, _vnode: &Vnode, _attr: SetAttr) -> Result<()> {
        Err(Error::ReadOnly)
    }

    /// Rejects writes to generated snapshots.
    fn write_at(&self, _vnode: &Vnode, _offset: u64, _source: &IoSource<'_>) -> Result<usize> {
        Err(Error::ReadOnly)
    }

    /// Rejects removal from the read-only procfs view.
    fn unlink(&self, _directory: &Vnode, _name: &[u8], _directory_only: bool) -> Result<()> {
        Err(Error::ReadOnly)
    }

    /// Rejects hard links in the read-only procfs view.
    fn link(&self, _directory: &Vnode, _name: &[u8], _target: &Vnode) -> Result<()> {
        Err(Error::ReadOnly)
    }

    /// Rejects rename in the read-only procfs view.
    fn rename(
        &self,
        _source_directory: &Vnode,
        _source_name: &[u8],
        _target_directory: &Vnode,
        _target_name: &[u8],
    ) -> Result<()> {
        Err(Error::ReadOnly)
    }
}

/// Parses a canonical process or descriptor number from a path component.
fn decimal(bytes: &[u8]) -> Result<usize> {
    if bytes.is_empty() || (bytes.len() > 1 && bytes[0] == b'0') {
        return Err(Error::NotFound);
    }
    bytes.iter().try_fold(0usize, |value, digit| {
        if !digit.is_ascii_digit() {
            return Err(Error::NotFound);
        }
        value
            .checked_mul(10)
            .and_then(|value| value.checked_add(usize::from(digit - b'0')))
            .ok_or(Error::NotFound)
    })
}
