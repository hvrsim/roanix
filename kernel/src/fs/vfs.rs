//! Global mount namespace, path traversal, and convenience VFS operations.
//!
//! Each attachment owns a filesystem and pins its parent mount. Path anchors
//! pin the attachment and may retain a named entry for reverse lookup. This
//! allows descriptors to survive unlink and prevents normal unmount while an
//! anchor or child mount is using the filesystem.
//!
//! The topology gate serializes mount-table changes with retained path updates.
//! The table itself only protects attachment relationships. Release its lock
//! before calling into a filesystem or destroying a retired attachment.

use alloc::{
    collections::{BTreeMap, VecDeque},
    format,
    sync::Arc,
    vec::Vec,
};
use core::sync::atomic::{AtomicU64, AtomicUsize, Ordering};

use crate::{
    proc::credentials::Credentials,
    sys::{
        event::Event,
        sync::{Once, RwLock},
    },
};

use super::{
    error::{Error, Result},
    file::{FileRef, OpenFile, OpenFlags},
    location::{self, Key as LocationKey, Location},
    path::{self, MAX_SYMLINK_DEPTH},
    vnode::{
        CreateKind, FileSystemRef, Permissions, StatFs, Vnode, VnodeAttr, VnodeKey, VnodeKind,
    },
};

static NEXT_MOUNT_ID: AtomicU64 = AtomicU64::new(1);
static NAMESPACE: Once<Namespace> = Once::new();
static MOUNT_CHANGED: Event = Event::new();

/// Notifies procfs mount-table watchers after a committed namespace change.
pub(super) fn mount_changed() -> &'static Event {
    &MOUNT_CHANGED
}

/// Number of filesystems mounted over a directory.
///
/// Mutation checks consult this before checking mount membership. Path walks
/// use the finer per-vnode covered hint to skip the shared namespace lock.
static COVERED_MOUNTS: AtomicUsize = AtomicUsize::new(0);

/// Stable identifier for one namespace mount.
#[derive(Copy, Clone, Debug, Eq, Ord, PartialEq, PartialOrd)]
pub struct MountId(u64);

/// One attachment that owns its filesystem and pins the parent mount.
struct Mount {
    id: MountId,
    filesystem: FileSystemRef,
    root: Vnode,
    source: Vec<u8>,
    covered: Option<Vnode>,
    // Children pin their parent. The namespace owns both. Parents never own
    // children, so this introduces no cycle and prevents detaching a subtree.
    parent: Option<MountRef>,
}

/// Shared ownership of an attachment held by the namespace and path anchors.
type MountRef = Arc<Mount>;

/// Published root and child mounts protected by the namespace table lock.
#[derive(Clone)]
struct NamespaceState {
    root: MountRef,
    mounted_at: BTreeMap<(MountId, VnodeKey), MountRef>,
}

/// Mount table used by normal path traversal or by a privately staged attachment plan.
struct Namespace {
    state: RwLock<NamespaceState>,
    /// Private staging tables have no published per-vnode coverage counts.
    published: bool,
}

/// A vnode pinned in a specific mount, with an optional retained directory entry.
#[derive(Clone)]
pub(crate) struct PathAnchor {
    vnode: Vnode,
    mount: MountRef,
    location: Option<Arc<Location>>,
}

/// Path-walk behavior selected by the caller.
struct WalkOptions {
    follow_final: bool,
    track: bool,
    create_mode: Option<u16>,
}

impl WalkOptions {
    /// Walks the current tree without publishing retained path entries.
    const fn lookup(follow_final: bool) -> Self {
        Self {
            follow_final,
            track: false,
            create_mode: None,
        }
    }

    /// Retains the resolved path for a working directory or open description.
    const fn tracked(follow_final: bool) -> Self {
        Self {
            follow_final,
            track: true,
            create_mode: None,
        }
    }
}

impl PathAnchor {
    /// Returns the vnode at this stable namespace location.
    pub(crate) fn vnode(&self) -> &Vnode {
        &self.vnode
    }

    /// Notifies directory watchers of a change to this retained entry.
    pub(crate) fn notify_parent(&self, mask: u32) {
        if crate::proc::inotify::is_watching()
            && let Some(location) = &self.location
        {
            let _topology = super::namespace::mutation();
            location.notify_parent(mask);
        }
    }

    /// Identifies the mount that supplied this namespace location.
    pub(crate) fn mount_id(&self) -> u64 {
        self.mount.id.0
    }

    /// Returns the filesystem that supplied this namespace location.
    pub(crate) fn filesystem(&self) -> &FileSystemRef {
        &self.mount.filesystem
    }
}

impl Mount {
    /// Validates the filesystem root and constructs an unattached root mount.
    fn root(filesystem: FileSystemRef, source: &[u8]) -> Result<MountRef> {
        let root = filesystem.root();

        if root.kind() != VnodeKind::Directory || root.key().filesystem != filesystem.id() {
            return Err(Error::NotDirectory);
        }

        Ok(Arc::new(Self {
            id: MountId(NEXT_MOUNT_ID.fetch_add(1, Ordering::Relaxed)),
            filesystem,
            root,
            source: copy_bytes(source)?,
            covered: None,
            parent: None,
        }))
    }

    /// Constructs an unpublished child attachment over an existing directory.
    fn child(
        filesystem: FileSystemRef,
        covered: Vnode,
        parent: &MountRef,
        source: Option<&[u8]>,
    ) -> Result<MountRef> {
        let root = filesystem.root();

        if root.kind() != VnodeKind::Directory
            || covered.kind() != VnodeKind::Directory
            || root.key().filesystem != filesystem.id()
        {
            return Err(Error::NotDirectory);
        }

        let source = copy_bytes(source.unwrap_or_else(|| filesystem.name().as_bytes()))?;

        Ok(Arc::new(Self {
            id: MountId(NEXT_MOUNT_ID.fetch_add(1, Ordering::Relaxed)),
            filesystem,
            root,
            source,
            covered: Some(covered),
            parent: Some(parent.clone()),
        }))
    }
}

impl Namespace {
    /// Creates a mount table initially containing only the root filesystem.
    fn new(filesystem: FileSystemRef, source: Option<&[u8]>, published: bool) -> Result<Self> {
        let source = source.unwrap_or_else(|| filesystem.name().as_bytes());
        let root = Mount::root(filesystem.clone(), source)?;

        Ok(Self {
            state: RwLock::new(NamespaceState {
                root,
                mounted_at: BTreeMap::new(),
            }),
            published,
        })
    }

    /// Pins the current root attachment before releasing the table lock.
    fn root(&self) -> MountRef {
        self.state.read().root.clone()
    }

    /// Pins this mount table's root, retaining its path for tracked walks.
    fn root_anchor(&self, track: bool) -> PathAnchor {
        let root = self.root();
        PathAnchor {
            vnode: root.root.clone(),
            mount: root,
            location: track.then(location::root),
        }
    }

    /// Returns the child mount above this vnode in the specified parent mount.
    fn mounted_at(&self, parent: MountId, vnode: &Vnode) -> Option<MountRef> {
        if self.published && !vnode.is_covered() {
            return None;
        }

        self.state
            .read()
            .mounted_at
            .get(&(parent, vnode.key()))
            .cloned()
    }
}

/// Installs the first root filesystem.
pub(crate) fn init_root(filesystem: FileSystemRef) -> Result<()> {
    if NAMESPACE.get().is_some() {
        return Err(Error::Busy);
    }

    let namespace = Namespace::new(filesystem, None, true)?;
    NAMESPACE.call_once(|| namespace);

    Ok(())
}

/// An attachment and the path where it should appear in the next mount table.
pub(super) type MountSpec = (&'static [u8], FileSystemRef);

/// Replaces the bootstrap root and its mounts after the entire new tree is ready.
pub(super) fn replace_root(
    filesystem: FileSystemRef,
    source: &[u8],
    mounts: impl IntoIterator<Item = MountSpec>,
) -> Result<()> {
    let topology = super::namespace::topology();
    let namespace = namespace()?;
    let mut staged = Namespace::new(filesystem, Some(source), false)?;
    stage_mounts(&staged, mounts)?;

    let mut state = namespace.state.write();

    for mount in state.mounted_at.values() {
        if let Some(covered) = &mount.covered {
            covered.remove_cover();
        }
    }

    for mount in staged.state.get_mut().mounted_at.values() {
        if let Some(covered) = &mount.covered {
            covered.add_cover();
        }
    }
    core::mem::swap(&mut *state, staged.state.get_mut());
    COVERED_MOUNTS.store(state.mounted_at.len(), Ordering::Release);
    drop(state);
    drop(topology);
    MOUNT_CHANGED.wake_all();

    // Cache flushes and release of detached filesystems can run callbacks.
    let retired = staged.state.get_mut();
    super::namecache::purge(retired.root.filesystem.id());

    for mount in retired.mounted_at.values() {
        super::namecache::purge(mount.filesystem.id());
    }

    Ok(())
}

/// Attaches a batch to the existing root as one namespace change.
pub(super) fn mount_batch(mounts: impl IntoIterator<Item = MountSpec>) -> Result<()> {
    let topology = super::namespace::topology();
    let namespace = namespace()?;
    let mut staged = Namespace {
        state: RwLock::new(namespace.state.read().clone()),
        published: false,
    };
    stage_mounts(&staged, mounts)?;

    let mut state = namespace.state.write();

    for (key, mount) in &staged.state.get_mut().mounted_at {
        if !state.mounted_at.contains_key(key)
            && let Some(covered) = &mount.covered
        {
            covered.add_cover();
        }
    }
    core::mem::swap(&mut *state, staged.state.get_mut());
    COVERED_MOUNTS.store(state.mounted_at.len(), Ordering::Release);
    drop(state);
    drop(topology);
    MOUNT_CHANGED.wake_all();

    Ok(())
}

/// Resolves a mount plan in order, including any earlier staged attachments.
fn stage_mounts(namespace: &Namespace, mounts: impl IntoIterator<Item = MountSpec>) -> Result<()> {
    for (path, filesystem) in mounts {
        attach_mount(namespace, path, filesystem, None)?;
    }

    Ok(())
}

/// Looks up a path from the global root namespace.
pub fn lookup(path: &[u8]) -> Result<Vnode> {
    Ok(resolve(&Credentials::ROOT, None, path, true)?.vnode)
}

/// Looks up a path without following a final symbolic link.
pub fn lookup_nofollow(path: &[u8]) -> Result<Vnode> {
    Ok(resolve(&Credentials::ROOT, None, path, false)?.vnode)
}

/// Resolves a path inside a candidate filesystem before installing it as root.
pub(super) fn lookup_in_filesystem(filesystem: &FileSystemRef, path: &[u8]) -> Result<Vnode> {
    let namespace = Namespace::new(filesystem.clone(), None, false)?;
    let (anchor, _) = resolve_in(
        &Credentials::ROOT,
        &namespace,
        None,
        path,
        WalkOptions::lookup(true),
    )?;

    Ok(anchor.vnode)
}

/// Returns an anchor for the namespace root.
pub(crate) fn root_anchor() -> Result<PathAnchor> {
    Ok(namespace()?.root_anchor(true))
}

/// Resolves a path relative to a stable directory anchor.
pub(crate) fn resolve_at(
    credentials: &Credentials,
    base: &PathAnchor,
    path: &[u8],
    follow_final: bool,
) -> Result<PathAnchor> {
    resolve(credentials, Some(base), path, follow_final)
}

/// Opens or creates a vnode and returns a shared open file description.
pub fn open(path: &[u8], flags: OpenFlags, mode: u16) -> Result<FileRef> {
    let root = root_anchor()?;
    open_at(&Credentials::ROOT, &root, path, flags, mode)
}

/// Opens or creates a vnode relative to a stable directory anchor.
pub(crate) fn open_at(
    credentials: &Credentials,
    base: &PathAnchor,
    path: &[u8],
    flags: OpenFlags,
    mode: u16,
) -> Result<FileRef> {
    let flags = if flags.contains(OpenFlags::PATH) {
        flags & (OpenFlags::PATH | OpenFlags::DIRECTORY | OpenFlags::NOFOLLOW)
    } else {
        flags
    };

    if !flags.intersects(OpenFlags::READ | OpenFlags::WRITE | OpenFlags::PATH) {
        return Err(Error::InvalidArgument);
    }

    if flags.contains(OpenFlags::TRUNCATE) && !flags.contains(OpenFlags::WRITE) {
        return Err(Error::PermissionDenied);
    }

    if flags.contains(OpenFlags::CREATE | OpenFlags::DIRECTORY) {
        return Err(Error::InvalidArgument);
    }

    // Registration must be atomic with respect to unlink and rename. The
    // backend open can sleep (for example when opening a FIFO), so it runs
    // after releasing the gate.
    let mutation = super::namespace::mutation();
    let exclusive = flags.contains(OpenFlags::CREATE | OpenFlags::EXCLUSIVE);
    let follow_final = !exclusive && !flags.contains(OpenFlags::NOFOLLOW);
    let (anchor, created) = resolve_in(
        credentials,
        namespace()?,
        Some(base),
        path,
        WalkOptions {
            create_mode: flags.contains(OpenFlags::CREATE).then_some(mode),
            ..WalkOptions::tracked(follow_final)
        },
    )?;

    if exclusive && !created {
        return Err(Error::AlreadyExists);
    }

    let vnode = anchor.vnode();

    if flags.contains(OpenFlags::NOFOLLOW)
        && !flags.contains(OpenFlags::PATH)
        && vnode.kind() == VnodeKind::Symlink
    {
        return Err(Error::SymlinkLoop);
    }

    if flags.contains(OpenFlags::DIRECTORY) && vnode.kind() != VnodeKind::Directory {
        return Err(Error::NotDirectory);
    }

    if vnode.kind() == VnodeKind::Directory && flags.contains(OpenFlags::WRITE) {
        return Err(Error::IsDirectory);
    }

    // A file created by this call is accessible regardless of the mode it was
    // created with, matching the POSIX open description.
    if !created && !flags.contains(OpenFlags::PATH) {
        let requested = if flags.contains(OpenFlags::READ) {
            READ
        } else {
            0
        } | if flags.contains(OpenFlags::WRITE) {
            WRITE
        } else {
            0
        };
        check_access(credentials, vnode, requested)?;
    }

    if flags.contains(OpenFlags::WRITE)
        && vnode.kind() == VnodeKind::Regular
        && anchor.mount.filesystem.read_only()
    {
        return Err(Error::ReadOnly);
    }

    drop(mutation);
    OpenFile::new(anchor, flags)
}

/// Creates an empty regular file.
pub fn create_file(path: &[u8], mode: u16) -> Result<Vnode> {
    let _mutation = super::namespace::mutation();
    let root = root_anchor()?;
    let (directory, parent) = resolve_parent(&Credentials::ROOT, Some(&root), path)?;

    if parent.trailing_slash {
        return Err(Error::IsDirectory);
    }
    create_child(
        &Credentials::ROOT,
        &directory.vnode,
        parent.name,
        CreateKind::Regular,
        mode,
    )
}

/// Creates an empty directory.
pub fn create_dir(path: &[u8], mode: u16) -> Result<Vnode> {
    let root = root_anchor()?;
    create_dir_at(&Credentials::ROOT, &root, path, mode)
}

/// Creates an empty regular file directly below a stable directory anchor.
pub(crate) fn create_file_at(base: &PathAnchor, name: &[u8], mode: u16) -> Result<Vnode> {
    let _mutation = super::namespace::mutation();
    base.vnode()
        .create(name, CreateKind::Regular, Permissions::root(mode))
}

/// Creates a socket rendezvous inode and retains its mount location.
pub(crate) fn create_socket_at(
    credentials: &Credentials,
    base: &PathAnchor,
    path: &[u8],
    mode: u16,
) -> Result<(Vnode, PathAnchor)> {
    let _mutation = super::namespace::mutation();
    let (directory, parent) = resolve_parent(credentials, Some(base), path)?;

    if parent.trailing_slash {
        return Err(Error::NotDirectory);
    }

    let node = create_child(
        credentials,
        &directory.vnode,
        parent.name,
        CreateKind::Socket,
        mode,
    )?;

    Ok((node, directory))
}

/// Creates a FIFO under a retained directory anchor.
pub(crate) fn create_fifo_at(
    credentials: &Credentials,
    base: &PathAnchor,
    path: &[u8],
    mode: u16,
) -> Result<Vnode> {
    let _mutation = super::namespace::mutation();
    let (directory, parent) = resolve_parent(credentials, Some(base), path)?;

    if parent.trailing_slash {
        return Err(Error::NotDirectory);
    }
    create_child(
        credentials,
        &directory.vnode,
        parent.name,
        CreateKind::Fifo,
        mode,
    )
}

/// Creates an empty directory directly below a stable directory anchor.
pub(crate) fn create_dir_at(
    credentials: &Credentials,
    base: &PathAnchor,
    path: &[u8],
    mode: u16,
) -> Result<Vnode> {
    let _mutation = super::namespace::mutation();
    let (directory, parent) = match resolve_parent(credentials, Some(base), path) {
        // Dot entries and the root are rejected as creation names.
        Err(Error::InvalidArgument) if resolve(credentials, Some(base), path, false).is_ok() => {
            return Err(Error::AlreadyExists);
        }
        result => result?,
    };

    check_access(credentials, &directory.vnode, SEARCH)?;

    match directory.vnode.lookup(parent.name) {
        Ok(_) => return Err(Error::AlreadyExists),
        Err(Error::NotFound) => {}
        Err(error) => return Err(error),
    }
    create_child(
        credentials,
        &directory.vnode,
        parent.name,
        CreateKind::Directory,
        mode,
    )
}

/// Creates a symbolic link.
pub fn symlink(target: &[u8], path: &[u8]) -> Result<Vnode> {
    let root = root_anchor()?;
    symlink_at(&Credentials::ROOT, target, &root, path)
}

/// Creates a symbolic link relative to a stable directory anchor.
pub(crate) fn symlink_at(
    credentials: &Credentials,
    target: &[u8],
    base: &PathAnchor,
    path: &[u8],
) -> Result<Vnode> {
    let _mutation = super::namespace::mutation();
    let (directory, parent) = resolve_parent(credentials, Some(base), path)?;

    // A symbolic link is not a directory, so a trailing separator cannot name
    // the object being created.
    if parent.trailing_slash {
        return Err(Error::NotDirectory);
    }
    path::validate_symlink_target(target)?;
    create_child(
        credentials,
        &directory.vnode,
        parent.name,
        CreateKind::Symlink(copy_bytes(target)?),
        0o777,
    )
}

/// Adds a hard link to an existing non-directory vnode.
pub fn link(existing: &[u8], new_path: &[u8]) -> Result<()> {
    let root = root_anchor()?;
    link_at(&Credentials::ROOT, &root, existing, true, &root, new_path)
}

/// Adds a hard link using independently anchored source and destination paths.
pub(crate) fn link_at(
    credentials: &Credentials,
    existing_base: &PathAnchor,
    existing: &[u8],
    follow_existing: bool,
    new_base: &PathAnchor,
    new_path: &[u8],
) -> Result<()> {
    let _mutation = super::namespace::mutation();
    let target = if existing.is_empty() {
        existing_base.clone()
    } else {
        resolve(credentials, Some(existing_base), existing, follow_existing)?
    };

    if target.vnode.kind() == VnodeKind::Directory {
        return Err(Error::PermissionDenied);
    }

    let (directory, parent) = resolve_parent(credentials, Some(new_base), new_path)?;

    if parent.trailing_slash {
        return Err(Error::NotDirectory);
    }

    if target.mount.id != directory.mount.id {
        return Err(Error::CrossDevice);
    }
    check_access(credentials, &directory.vnode, WRITE | SEARCH)?;

    if directory.mount.filesystem.read_only() {
        return Err(Error::ReadOnly);
    }
    directory.vnode.link(parent.name, &target.vnode)
}

/// Removes a non-directory path.
pub fn unlink(path: &[u8]) -> Result<()> {
    let root = root_anchor()?;
    unlink_at(&Credentials::ROOT, &root, path, false)
}

/// Removes a path relative to a stable directory anchor.
pub(crate) fn unlink_at(
    credentials: &Credentials,
    base: &PathAnchor,
    path: &[u8],
    remove_directory: bool,
) -> Result<()> {
    let _topology = super::namespace::topology();
    let (directory, parent) = resolve_parent(credentials, Some(base), path)?;
    let attributes = directory.vnode.getattr()?;
    check_mode(credentials, attributes, WRITE | SEARCH)?;

    if parent.trailing_slash
        || attributes.mode & 0o1000 != 0
        || COVERED_MOUNTS.load(Ordering::Acquire) != 0
    {
        let target = directory.vnode.lookup(parent.name)?;
        check_sticky(credentials, attributes, &target)?;

        // A trailing separator names a directory. Removing a non-directory
        // through such a path is a type mismatch rather than a missing entry.
        if parent.trailing_slash && target.kind() != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }

        // The namespace lock guards only the mount table. Holding it across the
        // filesystem operation would serialise every removal in the system and
        // invert the namespace/filesystem lock order. The separate mutation
        // gate excludes mount publication until this operation has finished.
        if target.is_covered() {
            return Err(Error::Busy);
        }
    }

    let retained = location::find(&location_key(&directory, parent.name));
    directory.vnode.unlink(parent.name, remove_directory)?;

    if let Some(retained) = retained {
        retained.unlink();
    }

    Ok(())
}

/// Removes an empty directory.
pub fn remove_dir(path: &[u8]) -> Result<()> {
    let root = root_anchor()?;
    unlink_at(&Credentials::ROOT, &root, path, true)
}

/// Atomically renames or replaces a path within one filesystem.
pub fn rename(source: &[u8], target: &[u8]) -> Result<()> {
    let root = root_anchor()?;
    rename_at(&Credentials::ROOT, &root, source, &root, target)
}

/// Atomically renames paths using independently anchored directories.
pub(crate) fn rename_at(
    credentials: &Credentials,
    source_base: &PathAnchor,
    source: &[u8],
    target_base: &PathAnchor,
    target: &[u8],
) -> Result<()> {
    let _topology = super::namespace::topology();
    let (source_directory, source_parent) = resolve_parent(credentials, Some(source_base), source)?;
    let (target_directory, target_parent) = resolve_parent(credentials, Some(target_base), target)?;

    if source_directory.mount.id != target_directory.mount.id {
        return Err(Error::CrossDevice);
    }

    let source_attrs = source_directory.vnode.getattr()?;
    let target_attrs = target_directory.vnode.getattr()?;
    check_mode(credentials, source_attrs, WRITE | SEARCH)?;
    check_mode(credentials, target_attrs, WRITE | SEARCH)?;
    let source_vnode = source_directory.vnode.lookup(source_parent.name)?;
    check_sticky(credentials, source_attrs, &source_vnode)?;
    let target_vnode = match target_directory.vnode.lookup(target_parent.name) {
        Ok(vnode) => Some(vnode),
        Err(Error::NotFound) => None,
        Err(error) => return Err(error),
    };

    if let Some(node) = &target_vnode {
        check_sticky(credentials, target_attrs, node)?;
    }

    if source_parent.trailing_slash && source_vnode.kind() != VnodeKind::Directory {
        return Err(Error::NotDirectory);
    }

    if target_parent.trailing_slash {
        let kind = target_vnode
            .as_ref()
            .map_or_else(|| source_vnode.kind(), Vnode::kind);
        if kind != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }
    }

    if source_vnode.is_covered() || target_vnode.as_ref().is_some_and(Vnode::is_covered) {
        return Err(Error::Busy);
    }

    let same_inode = target_vnode
        .as_ref()
        .is_some_and(|node| node.key() == source_vnode.key());
    let source_location = location::find(&location_key(&source_directory, source_parent.name));
    let target_key = location_key(&target_directory, target_parent.name);
    let target_location = location::find(&target_key);

    // Prepare every fallible path operation before committing the rename.
    let new_parent = source_location
        .as_ref()
        .map(|_| tracked_location(&target_directory))
        .transpose()?;
    source_directory.vnode.rename(
        source_parent.name,
        &target_directory.vnode,
        target_parent.name,
    )?;

    if !same_inode {
        if let Some(target) = target_location {
            target.unlink();
        }

        if let (Some(source), Some(parent)) = (source_location, new_parent) {
            source.rename(parent, target_key);
        }
    }

    if !same_inode && source_vnode.kind() == VnodeKind::Directory {
        drop(_topology);
        MOUNT_CHANGED.wake_all();
    }

    Ok(())
}

/// Mounts a filesystem over an existing directory.
pub fn mount(path: &[u8], filesystem: FileSystemRef) -> Result<MountId> {
    mount_with_source(path, filesystem, None)
}

/// Mounts a filesystem while retaining the source name reported in procfs.
pub(crate) fn mount_with_source(
    path: &[u8],
    filesystem: FileSystemRef,
    source: Option<&[u8]>,
) -> Result<MountId> {
    let topology = super::namespace::topology();
    let id = attach_mount(namespace()?, path, filesystem, source)?;
    drop(topology);
    MOUNT_CHANGED.wake_all();

    Ok(id)
}

/// Attaches a prepared filesystem under the caller's topology guard.
/// A private namespace records the change without publishing coverage hints.
fn attach_mount(
    namespace: &Namespace,
    path: &[u8],
    filesystem: FileSystemRef,
    source: Option<&[u8]>,
) -> Result<MountId> {
    let split = path::split_parent(path)?;
    let (parent, _) = resolve_in(
        &Credentials::ROOT,
        namespace,
        None,
        split.parent,
        WalkOptions::lookup(true),
    )?;

    let mut covered = parent.vnode.lookup(split.name)?;
    let parent_mount = if covered.kind() == VnodeKind::Symlink {
        let (target, _) = resolve_in(
            &Credentials::ROOT,
            namespace,
            None,
            path,
            WalkOptions::lookup(true),
        )?;

        if target.vnode.key() == target.mount.root.key() {
            return Err(Error::Busy);
        }
        covered = target.vnode;
        target.mount
    } else {
        parent.mount
    };

    if covered.kind() != VnodeKind::Directory {
        return Err(Error::NotDirectory);
    }

    // Prepare the filesystem before taking the table lock. The topology gate
    // keeps both the parent mount and covered directory attached throughout.
    let mount = Mount::child(filesystem, covered.clone(), &parent_mount, source)?;
    let key = (parent_mount.id, covered.key());
    let mut state = namespace.state.write();

    if state.mounted_at.contains_key(&key) {
        return Err(Error::Busy);
    }

    let id = mount.id;
    state.mounted_at.insert(key, mount);

    // A walker seeing true must take the shared namespace lock and therefore
    // observes the entry above. A false observation may precede this mount.
    if namespace.published {
        covered.add_cover();
        COVERED_MOUNTS.store(state.mounted_at.len(), Ordering::Release);
    }

    Ok(id)
}

/// Renders the live global mount namespace for procfs. No filesystem callback
/// runs while the namespace table is locked. The topology gate also prevents
/// renames from making a directory path inconsistent during the snapshot.
pub(super) fn proc_mounts(mountinfo: bool) -> Result<Vec<u8>> {
    let _mutation = super::namespace::mutation();
    let namespace = namespace()?;
    let mounts = {
        let state = namespace.state.read();
        let mut mounts = Vec::new();
        mounts
            .try_reserve_exact(state.mounted_at.len() + 1)
            .map_err(|_| Error::OutOfMemory)?;
        mounts.push(state.root.clone());
        mounts.extend(state.mounted_at.values().cloned());
        mounts
    };

    let mut output = Vec::new();

    for mount in mounts {
        let path = match (&mount.covered, &mount.parent) {
            (Some(covered), Some(parent)) => directory_path(PathAnchor {
                vnode: covered.clone(),
                mount: parent.clone(),
                location: None,
            })?,
            _ => b"/".to_vec(),
        };

        let options = if mount.filesystem.read_only() {
            b"ro".as_slice()
        } else {
            b"rw"
        };

        if mountinfo {
            let device = mount.filesystem.id().get();
            let major = ((device >> 8) & 0xfff) | ((device >> 32) & 0xfffff000);
            let minor = (device & 0xff) | ((device >> 12) & 0xffffff00);
            let parent = mount
                .parent
                .as_ref()
                .map_or(mount.id.0, |parent| parent.id.0);
            output.extend_from_slice(
                format!("{} {parent} {major}:{minor} / ", mount.id.0).as_bytes(),
            );
            escape_mount_field(&mut output, &path);
            output.push(b' ');
            output.extend_from_slice(options);
            output.extend_from_slice(b" - ");
            output.extend_from_slice(mount.filesystem.name().as_bytes());
            output.push(b' ');
            escape_mount_field(&mut output, &mount.source);
            output.push(b' ');
            output.extend_from_slice(options);
        } else {
            escape_mount_field(&mut output, &mount.source);
            output.push(b' ');
            escape_mount_field(&mut output, &path);
            output.push(b' ');
            output.extend_from_slice(mount.filesystem.name().as_bytes());
            output.push(b' ');
            output.extend_from_slice(options);
            output.extend_from_slice(b" 0 0");
        }
        output.push(b'\n');
    }

    Ok(output)
}

/// Escapes whitespace and backslashes in a procfs mount field.
fn escape_mount_field(output: &mut Vec<u8>, field: &[u8]) {
    for byte in field {
        match byte {
            b' ' => output.extend_from_slice(b"\\040"),
            b'\t' => output.extend_from_slice(b"\\011"),
            b'\n' => output.extend_from_slice(b"\\012"),
            b'\\' => output.extend_from_slice(b"\\134"),
            byte => output.push(*byte),
        }
    }
}

// Called with the topology gate held, so namespace mutations cannot detach an
// ancestor or change its name while we find the directory's canonical path.
/// Renders a procfs link target from its retained entry or canonical directory path.
pub(super) fn proc_path(anchor: PathAnchor) -> Result<Vec<u8>> {
    let _mutation = super::namespace::mutation();

    if let Some(location) = &anchor.location {
        return location.path(true);
    }
    directory_path(anchor)
}

/// Retains a searchable directory and its namespace path for chdir.
pub(crate) fn resolve_working_directory(
    credentials: &Credentials,
    base: &PathAnchor,
    path: &[u8],
) -> Result<PathAnchor> {
    let _mutation = super::namespace::mutation();
    let (mut anchor, _) = resolve_in(
        credentials,
        namespace()?,
        Some(base),
        path,
        WalkOptions::tracked(true),
    )?;

    if anchor.vnode.kind() != VnodeKind::Directory {
        return Err(Error::NotDirectory);
    }
    check_access(credentials, &anchor.vnode, SEARCH)?;

    if anchor.location.is_none() {
        anchor.location = Some(tracked_location(&anchor)?);
    }

    Ok(anchor)
}

/// Renders a live working directory with namespace mutations excluded.
pub(super) fn working_directory_path(anchor: PathAnchor) -> Result<Vec<u8>> {
    let _mutation = super::namespace::mutation();
    let mut mount = &anchor.mount;

    while let Some(parent) = &mount.parent {
        mount = parent;
    }

    if mount.id != namespace()?.root().id {
        return Err(Error::NotFound);
    }

    tracked_location(&anchor)?.path(false)
}

/// Builds the index key for a component in a particular mounted directory.
fn location_key(directory: &PathAnchor, name: &[u8]) -> LocationKey {
    LocationKey::new(directory.mount.id, directory.vnode.key(), name)
}

// A relative lookup can start at an untracked anchor. Reconstruct only that base.
// subsequent components retain their edges directly during the path walk.
// The caller holds either the namespace mutation or topology gate.
/// Reconstructs retained entries for an anchor whose earlier lookup was untracked.
fn tracked_location(anchor: &PathAnchor) -> Result<Arc<Location>> {
    if let Some(location) = &anchor.location {
        return Ok(location.clone());
    }

    let mut current = anchor.clone();
    let mut edges = Vec::new();
    let mut length = 0usize;
    let root = loop {
        if let Some(location) = current.location {
            break location;
        }

        if current.vnode.key() == current.mount.root.key() {
            match (&current.mount.covered, &current.mount.parent) {
                (Some(covered), Some(parent)) => {
                    current.vnode = covered.clone();
                    current.mount = parent.clone();
                    continue;
                }
                _ => break location::root(),
            }
        }

        let child = current.vnode.key();
        let parent = current.vnode.parent()?;
        let name = child_name(&parent, child)?;
        length = length
            .checked_add(name.len() + 1)
            .ok_or(Error::NameTooLong)?;
        if length > path::MAX_PATH_LEN {
            return Err(Error::NameTooLong);
        }
        current.vnode = parent;
        edges.push((location_key(&current, &name), child));
    };

    Ok(edges.into_iter().rev().fold(root, |parent, (key, child)| {
        location::retain(parent, key, child)
    }))
}

// Filesystems expose parent identity for directories. The name comes from
// that parent's entries. This also respects filesystems without name caching.
/// Finds a non-dot directory entry by its vnode identity using bounded readdir batches.
fn child_name(parent: &Vnode, child: VnodeKey) -> Result<Vec<u8>> {
    let mut cursor = 0;

    loop {
        let (entries, next) = parent.readdir(cursor, 64)?;

        if let Some(entry) = entries.iter().find(|entry| {
            entry.key == child && entry.name.as_ref() != b"." && entry.name.as_ref() != b".."
        }) {
            return copy_bytes(&entry.name);
        }

        if entries.is_empty() || next == cursor {
            return Err(Error::NotFound);
        }
        cursor = next;
    }
}

/// Renders a canonical directory path by walking parents and mount boundaries.
fn directory_path(mut anchor: PathAnchor) -> Result<Vec<u8>> {
    let mut names = Vec::new();
    let mut bytes = 0usize;

    loop {
        if anchor.vnode.key() == anchor.mount.root.key() {
            match (&anchor.mount.covered, &anchor.mount.parent) {
                (Some(covered), Some(parent)) => {
                    anchor = PathAnchor {
                        vnode: covered.clone(),
                        mount: parent.clone(),
                        location: None,
                    };
                    continue;
                }
                _ => break,
            }
        }

        let parent = anchor.vnode.parent()?;
        let name = child_name(&parent, anchor.vnode.key())?;
        bytes = bytes
            .checked_add(name.len() + 1)
            .ok_or(Error::NameTooLong)?;
        if bytes > path::MAX_PATH_LEN {
            return Err(Error::NameTooLong);
        }
        names.push(name);
        anchor.vnode = parent;
    }

    let mut output = Vec::new();
    output
        .try_reserve_exact(bytes.max(1))
        .map_err(|_| Error::OutOfMemory)?;
    output.push(b'/');

    for name in names.iter().rev() {
        if output.len() > 1 {
            output.push(b'/');
        }
        output.extend_from_slice(name);
    }

    Ok(output)
}

/// Detaches the filesystem mounted at `path`.
pub fn unmount(path: &[u8], follow_final: bool) -> Result<()> {
    let _topology = super::namespace::topology();
    let namespace = namespace()?;
    let anchor = resolve(&Credentials::ROOT, None, path, follow_final)?;
    let mut state = namespace.state.write();

    // Only the root of a covering mount can be detached. An ordinary descendant
    // stays attached to its parent filesystem.
    if anchor.vnode.key() != anchor.mount.root.key() {
        return Err(Error::InvalidArgument);
    }

    let Some(covered) = anchor.mount.covered.as_ref() else {
        // The root mount covers nothing and cannot be detached.
        return Err(Error::InvalidArgument);
    };

    let parent = anchor.mount.parent.as_ref().ok_or(Error::Io)?;
    let key = (parent.id, covered.key());
    let Some(mount) = state.mounted_at.get(&key) else {
        return Err(Error::InvalidArgument);
    };

    if mount.id != anchor.mount.id {
        return Err(Error::InvalidArgument);
    }

    // The traversal above holds one reference in `anchor`, and the table holds
    // the other. Anything else means the mount is still in use.
    if Arc::strong_count(mount) > 2 {
        return Err(Error::Busy);
    }

    if !anchor.mount.filesystem.read_only() {
        // Journal and block I/O can sleep. Keep the topology stable while
        // dropping the table lock, then recheck references before detaching.
        drop(state);
        anchor.mount.filesystem.sync()?;
        state = namespace.state.write();

        if Arc::strong_count(&anchor.mount) > 2 {
            return Err(Error::Busy);
        }
    }

    let detached = state.mounted_at.remove(&key);
    covered.remove_cover();
    COVERED_MOUNTS.store(state.mounted_at.len(), Ordering::Release);
    drop(state);
    drop(_topology);
    super::namecache::purge(anchor.mount.filesystem.id());
    drop(detached);
    MOUNT_CHANGED.wake_all();

    Ok(())
}

/// Returns filesystem statistics for the mount containing `path`.
pub fn statfs(path: &[u8]) -> Result<StatFs> {
    Ok(resolve(&Credentials::ROOT, None, path, true)?
        .mount
        .filesystem
        .statfs())
}

/// Flushes every filesystem currently present in the namespace.
pub fn sync_all() -> Result<()> {
    let namespace = namespace()?;
    let filesystems = {
        let state = namespace.state.read();
        let mut filesystems = Vec::new();
        filesystems
            .try_reserve(state.mounted_at.len().saturating_add(1))
            .map_err(|_| Error::OutOfMemory)?;
        filesystems.push(state.root.filesystem.clone());
        filesystems.extend(
            state
                .mounted_at
                .values()
                .map(|mount| mount.filesystem.clone()),
        );
        filesystems
    };

    for filesystem in filesystems {
        filesystem.sync()?;
    }

    Ok(())
}

/// Returns the global mount table after its boot-time publication.
fn namespace() -> Result<&'static Namespace> {
    NAMESPACE.get().ok_or(Error::Io)
}

pub(crate) const SEARCH: u16 = 1;
pub(crate) const WRITE: u16 = 2;
pub(crate) const READ: u16 = 4;

/// Checks owner, group, or other mode bits against current vnode metadata.
pub(crate) fn check_access(credentials: &Credentials, vnode: &Vnode, requested: u16) -> Result<()> {
    check_mode(credentials, vnode.getattr()?, requested)
}

/// Checks access using an attribute snapshot already collected by the caller.
pub(crate) fn check_mode(
    credentials: &Credentials,
    attrs: VnodeAttr,
    requested: u16,
) -> Result<()> {
    if mode_allows(
        credentials,
        attrs.uid,
        attrs.gid,
        attrs.mode,
        attrs.kind,
        requested,
    ) {
        Ok(())
    } else {
        Err(Error::PermissionDenied)
    }
}

/// Applies mode-bit selection and root execute rules to the requested access.
pub(crate) fn mode_allows(
    credentials: &Credentials,
    uid: u32,
    gid: u32,
    mode: u16,
    kind: VnodeKind,
    requested: u16,
) -> bool {
    if credentials.is_root() {
        return requested & SEARCH == 0 || kind == VnodeKind::Directory || mode & 0o111 != 0;
    }

    let shift = if credentials.users.effective == uid {
        6
    } else if credentials.in_group(gid) {
        3
    } else {
        0
    };
    ((mode >> shift) & requested) == requested
}

/// Checks ownership rules for unlink or rename in a sticky directory.
fn check_sticky(credentials: &Credentials, directory: VnodeAttr, child: &Vnode) -> Result<()> {
    if directory.mode & 0o1000 != 0
        && !credentials.is_root()
        && credentials.users.effective != directory.uid
        && credentials.users.effective != child.getattr()?.uid
    {
        return Err(Error::OperationNotPermitted);
    }

    Ok(())
}

/// Checks parent permissions and applies set-group inheritance before publishing an entry.
fn create_child(
    credentials: &Credentials,
    directory: &Vnode,
    name: &[u8],
    kind: CreateKind,
    mode: u16,
) -> Result<Vnode> {
    if directory.kind() != VnodeKind::Directory {
        return Err(Error::NotDirectory);
    }

    let attrs = directory.getattr()?;
    check_mode(credentials, attrs, WRITE | SEARCH)?;
    let mut permissions = Permissions {
        mode: mode & 0o7777,
        uid: credentials.users.effective,
        gid: credentials.groups.effective,
    };

    if attrs.mode & 0o2000 != 0 {
        permissions.gid = attrs.gid;
    }

    if !credentials.is_root() && !credentials.in_group(permissions.gid) {
        permissions.mode &= !0o2000;
    }

    if attrs.mode & 0o2000 != 0 && matches!(kind, CreateKind::Directory) {
        permissions.mode |= 0o2000;
    }
    directory.create(name, kind, permissions)
}

/// Retains and opens an executable file after checking search permission.
pub(crate) fn open_executable(
    credentials: &Credentials,
    base: &PathAnchor,
    path: &[u8],
) -> Result<FileRef> {
    let mutation = super::namespace::mutation();
    let (anchor, _) = resolve_in(
        credentials,
        namespace()?,
        Some(base),
        path,
        WalkOptions::tracked(true),
    )?;

    if anchor.vnode.kind() != VnodeKind::Regular {
        return Err(Error::PermissionDenied);
    }
    check_access(credentials, &anchor.vnode, SEARCH)?;

    drop(mutation);
    OpenFile::new(anchor, OpenFlags::READ)
}

/// Splits a pathname and resolves the directory holding its final component.
fn resolve_parent<'a>(
    credentials: &Credentials,
    base: Option<&PathAnchor>,
    path: &'a [u8],
) -> Result<(PathAnchor, path::ParentPath<'a>)> {
    let parent = path::split_parent(path)?;

    Ok((resolve(credentials, base, parent.parent, true)?, parent))
}

/// Walks the current namespace without retaining each directory entry.
fn resolve(
    credentials: &Credentials,
    base: Option<&PathAnchor>,
    path: &[u8],
    follow_final: bool,
) -> Result<PathAnchor> {
    let (anchor, _) = resolve_in(
        credentials,
        namespace()?,
        base,
        path,
        WalkOptions::lookup(follow_final),
    )?;

    Ok(anchor)
}

/// Walks one mount table and optionally retains entries or creates the missing final file.
///
/// The caller holds the topology gate when retaining entries or creating a file.
fn resolve_in(
    credentials: &Credentials,
    namespace: &Namespace,
    base: Option<&PathAnchor>,
    path: &[u8],
    options: WalkOptions,
) -> Result<(PathAnchor, bool)> {
    let WalkOptions {
        follow_final,
        track,
        create_mode,
    } = options;

    let parsed = path::parse(path)?;
    let base = base.filter(|_| !parsed.absolute);
    let mut current = match base {
        Some(base) => base.clone(),
        None => namespace.root_anchor(track),
    };

    if track && current.location.is_none() {
        current.location = Some(tracked_location(&current)?);
    }

    let mut components = parsed.components;

    // A path that ends with a separator resolves as though a trailing `.` were
    // appended, so the final component is always followed and must be a
    // directory.
    let mut require_directory = parsed.trailing_slash;
    let follow_final = follow_final || parsed.trailing_slash;

    // Only symbolic-link expansion needs owned path components. Cache hits
    // on ordinary paths do not allocate.
    let mut pending: VecDeque<Vec<u8>> = VecDeque::new();
    let mut symlink_depth = 0usize;
    let mut created = false;

    loop {
        let owned = pending.pop_front();
        let component: &[u8] = match &owned {
            Some(value) => value,
            None => match components.next() {
                Some(value) => value,
                None => break,
            },
        };

        if current.vnode.kind() != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }

        check_access(credentials, &current.vnode, SEARCH)?;

        if component == b"." {
            continue;
        }

        if component == b".." {
            current = ascend(current)?;
            continue;
        }

        let child = match (current.vnode.lookup(component), create_mode) {
            (Err(Error::NotFound), Some(mode))
                if pending.is_empty() && components.peek().is_none() =>
            {
                if require_directory {
                    return Err(Error::IsDirectory);
                }

                if track && current.location.is_none() {
                    current.location = Some(tracked_location(&current)?);
                }

                match create_child(
                    credentials,
                    &current.vnode,
                    component,
                    CreateKind::Regular,
                    mode,
                ) {
                    Ok(child) => {
                        created = true;
                        child
                    }

                    // Other creators share the gate. Resolve the winning
                    // entry normally, including any final symbolic link.
                    Err(Error::AlreadyExists) => current.vnode.lookup(component)?,
                    Err(error) => return Err(error),
                }
            }
            (child, _) => child?,
        };

        if child.kind() == VnodeKind::Symlink
            && (follow_final || !pending.is_empty() || components.peek().is_some())
        {
            let final_component = pending.is_empty() && components.peek().is_none();
            symlink_depth += 1;

            if symlink_depth > MAX_SYMLINK_DEPTH {
                return Err(Error::SymlinkLoop);
            }

            if let Some(anchor) = child.path_link()? {
                current = anchor;
                continue;
            }

            let link = child.readlink()?;
            let target = path::parse(&link)?;
            require_directory |= target.trailing_slash && final_component;

            if target.absolute {
                current = namespace.root_anchor(track);
            }
            pending
                .try_reserve(target.components.count())
                .map_err(|_| Error::OutOfMemory)?;
            for component in link.rsplit(|byte| *byte == b'/').filter(|c| !c.is_empty()) {
                pending.push_front(copy_bytes(component)?);
            }
            continue;
        }

        current.location = if track {
            Some(location::retain(
                tracked_location(&current)?,
                location_key(&current, component),
                child.key(),
            ))
        } else {
            None
        };
        current.vnode = child;

        if let Some(mount) = namespace.mounted_at(current.mount.id, &current.vnode) {
            current.vnode = mount.root.clone();
            current.mount = mount;
        }
    }

    if require_directory {
        if current.vnode.kind() != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }

        check_access(credentials, &current.vnode, SEARCH)?;
    }

    Ok((current, created))
}

/// Walks a parent edge, crossing back to the containing mount when needed.
fn ascend(mut current: PathAnchor) -> Result<PathAnchor> {
    if current.mount.parent.is_none() && current.vnode.key() == current.mount.root.key() {
        return Ok(current);
    }

    current.location = current
        .location
        .as_ref()
        .and_then(|location| location.parent());
    if current.vnode.key() == current.mount.root.key() {
        let Some(covered) = current.mount.covered.as_ref() else {
            return Ok(current);
        };

        let Some(parent_mount) = current.mount.parent.clone() else {
            return Err(Error::Io);
        };
        current.vnode = covered.parent()?;
        current.mount = parent_mount;
        return Ok(current);
    }

    current.vnode = current.vnode.parent()?;

    Ok(current)
}

/// Copies a path or mount field into a fallibly allocated buffer.
fn copy_bytes(bytes: &[u8]) -> Result<Vec<u8>> {
    let mut copy = Vec::new();
    copy.try_reserve_exact(bytes.len())
        .map_err(|_| Error::OutOfMemory)?;
    copy.extend_from_slice(bytes);

    Ok(copy)
}
