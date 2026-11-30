//! Live device metadata for libudev and the device manager.
//!
//! Device nodes come from devfs, and USB interfaces come from the hardware
//! tree so userspace can enumerate them before a class driver binds.

use super::vnode::{
    DirEntry, FileSystem, FilesystemId, NodeId, StatFs, Vnode, VnodeAttr, VnodeCache, VnodeKey,
    VnodeKind, VnodeOps,
};
use super::{
    Error, OpenFlags, Result,
    devfs::{self, DeviceInfo, DeviceNodeKind},
    io::read_snapshot,
};
use crate::{
    device::{self, UsbInterface},
    mem::{IoSink, IoSource},
    sys::sync::{Mutex, Once},
};
use alloc::{
    boxed::Box,
    collections::BTreeMap,
    format,
    string::String,
    sync::{Arc, Weak},
    vec::Vec,
};
use core::any::Any;

static SEQUENCE: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);

/// Publishes one native device lifecycle event using the Linux uevent format.
pub(crate) fn emit(action: &str, device: &DeviceInfo) {
    // Seat tags belong to the input parent. Publish it before its event node
    // appears and remove it only after the event node has gone away.
    let input = device.subsystem() == "input";

    if input && action == "add" {
        emit_full(action, device, true, None);
    }
    emit_full(action, device, false, None);

    if input && action == "remove" {
        emit_full(action, device, true, None);
    }
}

/// Renders a device or its synthetic input parent into one uevent.
fn emit_full(action: &str, device: &DeviceInfo, parent: bool, uuid: Option<&str>) {
    let mut path = device.syspath();

    if parent {
        path.truncate(path.rfind('/').unwrap_or(path.len()));
    }

    let metadata = if parent {
        Vec::new()
    } else {
        Data::Uevent(device.clone()).bytes()
    };
    broadcast(action, &path, device.subsystem(), metadata, uuid);
}

/// Builds the sysfs leaf name for a USB interface.
fn usb_name(interface: UsbInterface) -> String {
    format!("interface-{}", interface.id)
}

/// Broadcasts an interface event for udev hotplug or coldplug.
pub(crate) fn emit_usb(action: &str, interface: UsbInterface, uuid: Option<&str>) {
    let path = format!("devices/virtual/usb/{}", usb_name(interface));
    broadcast(action, &path, "usb", Data::Usb(interface).bytes(), uuid);
}

/// Assigns the uevent sequence and sends the Linux-format netlink payload.
fn broadcast(action: &str, path: &str, subsystem: &str, metadata: Vec<u8>, uuid: Option<&str>) {
    let sequence = SEQUENCE.fetch_add(1, core::sync::atomic::Ordering::AcqRel) + 1;
    let mut payload = format!(
        "{action}@/{path}\0ACTION={action}\0DEVPATH=/{path}\0SUBSYSTEM={subsystem}\0SEQNUM={sequence}\0"
    )
    .into_bytes();

    if let Some(uuid) = uuid {
        payload.extend(format!("SYNTH_UUID={uuid}\0").into_bytes());
    }
    payload.extend(
        metadata
            .into_iter()
            .map(|byte| if byte == b'\n' { 0 } else { byte }),
    );
    crate::proc::unix::broadcast_uevent(&payload);
}

/// Kernel-owned sysfs device view.
pub struct Sysfs {
    id: FilesystemId,
    root: Once<Vnode>,
    nodes: VnodeCache,
}

/// Contents or generator associated with a published sysfs entry.
#[derive(Clone)]
enum Data {
    Directory,
    Sequence,
    Link(String),
    File(Vec<u8>),
    Uevent(DeviceInfo),
    Usb(UsbInterface),
    InputParent(DeviceInfo),
    InputAttribute(DeviceInfo, &'static str),
}

/// Published node identity, device generation, and entry contents.
#[derive(Clone)]
struct Entry {
    id: u64,
    generation: u64,
    data: Data,
}

/// Refers to one path and incarnation in the published device tree.
struct SysNode {
    filesystem: Weak<Sysfs>,
    path: String,
    id: u64,
}

/// Immutable path index of one sysfs snapshot.
type Tree = BTreeMap<String, Entry>;

impl Data {
    /// Classifies synthetic directories, regular files, and symbolic links.
    fn kind(&self) -> VnodeKind {
        match self {
            Self::Directory => VnodeKind::Directory,
            Self::Link(_) => VnodeKind::Symlink,
            _ => VnodeKind::Regular,
        }
    }

    /// Renders static entry contents or dynamic discovery metadata.
    fn bytes(&self) -> Vec<u8> {
        match self {
            Self::File(bytes) => bytes.clone(),
            Self::Sequence => {
                format!("{}\n", SEQUENCE.load(core::sync::atomic::Ordering::Acquire)).into_bytes()
            }
            Self::Usb(interface) => {
                let [_, class, subclass, protocol] = interface.class.to_be_bytes();
                format!("DEVTYPE=usb_interface\nINTERFACE={class}/{subclass}/{protocol}\n")
                    .into_bytes()
            }
            Self::Uevent(device) => {
                let (major, minor) = device.numbers();
                let mut text = format!("MAJOR={major}\nMINOR={minor}\nDEVNAME={}\n", device.path);

                match &device.kind {
                    DeviceNodeKind::Block {
                        partition: Some(partition),
                        ..
                    } => {
                        text.push_str(&format!("DEVTYPE=partition\nPARTN={}\n", partition.number));

                        if let Some(uuid) = partition.uuid {
                            text.push_str(&format!("PARTUUID={}\n", format_gpt_uuid(uuid)));
                        }
                    }
                    DeviceNodeKind::Block {
                        partition: None, ..
                    } => text.push_str("DEVTYPE=disk\n"),
                    DeviceNodeKind::Character if device.subsystem() == "drm" => {
                        text.push_str("DEVTYPE=drm_minor\n");
                    }
                    DeviceNodeKind::Character => {}
                }
                text.into_bytes()
            }
            _ => Vec::new(),
        }
    }
}

/// Formats a binary GPT partition identifier for Linux uevent consumers.
fn format_gpt_uuid(uuid: [u8; 16]) -> String {
    let [a, b, c, d, e, f, g, h, i, j, k, l, m, n, o, p] = uuid;

    // GPT stores the first three GUID fields in little-endian byte order.
    format!(
        "{:08x}-{:04x}-{:04x}-{i:02x}{j:02x}-{k:02x}{l:02x}{m:02x}{n:02x}{o:02x}{p:02x}",
        u32::from_le_bytes([a, b, c, d]),
        u16::from_le_bytes([e, f]),
        u16::from_le_bytes([g, h]),
    )
}

/// Adds an entry before the snapshot is assigned published node identities.
fn insert(tree: &mut Tree, path: String, generation: u64, data: Data) {
    tree.insert(
        path,
        Entry {
            id: 0,
            generation,
            data,
        },
    );
}

/// Adds a synthetic directory to the tree being built.
fn directory(tree: &mut Tree, path: &str, generation: u64) {
    insert(tree, String::from(path), generation, Data::Directory);
}

/// Filesystem view and the device generations from which it was built.
struct CachedTree {
    generations: (u64, u64),
    entries: Arc<Tree>,
}

/// Serialized publication state for sysfs snapshots and vnode identities.
struct TreeCache {
    current: Option<CachedTree>,
    next_id: u64,
}

static TREE: Mutex<TreeCache> = Mutex::new(TreeCache {
    current: None,
    next_id: 1,
});

/// Returns a consistent snapshot, rebuilding after device or USB changes.
fn tree() -> Result<Arc<Tree>> {
    let mut cache = TREE.lock();
    let devfs = devfs::global()?;

    loop {
        let generations = (devfs.generation(), device::usb_generation());

        if let Some(cached) = cache.current.as_ref()
            && cached.generations == generations
        {
            return Ok(cached.entries.clone());
        }

        let mut entries = build_tree()?;

        if generations != (devfs.generation(), device::usb_generation()) {
            continue;
        }

        let mut next_id = cache.next_id;

        for (path, entry) in &mut entries {
            if let Some(previous) = cache
                .current
                .as_ref()
                .and_then(|cached| cached.entries.get(path))
                && previous.generation == entry.generation
            {
                entry.id = previous.id;
            } else {
                entry.id = next_id;
                next_id = next_id.checked_add(1).ok_or(Error::NoSpace)?;
            }
        }

        let entries = Arc::new(entries);
        cache.next_id = next_id;
        let retired = cache.current.replace(CachedTree {
            generations,
            entries: entries.clone(),
        });
        drop(cache);
        drop(retired);
        return Ok(entries);
    }
}

/// Builds a candidate view from the device registry and USB interface snapshots.
fn build_tree() -> Result<Tree> {
    let mut tree = Tree::new();

    for path in [
        "",
        "devices",
        "devices/virtual",
        "class",
        "block",
        "dev",
        "dev/char",
        "dev/block",
        "bus",
        "bus/usb",
        "bus/usb/devices",
        "devices/virtual/usb",
        "fs",
        "fs/cgroup",
        "kernel",
    ] {
        directory(&mut tree, path, 0);
    }
    insert(
        &mut tree,
        String::from("kernel/uevent_seqnum"),
        0,
        Data::Sequence,
    );

    for interface in device::usb_interfaces() {
        let name = usb_name(interface);
        let path = format!("devices/virtual/usb/{name}");
        directory(&mut tree, &path, interface.id);
        insert(
            &mut tree,
            format!("{path}/subsystem"),
            interface.id,
            Data::Link(String::from("/sys/bus/usb")),
        );
        insert(
            &mut tree,
            format!("bus/usb/devices/{name}"),
            interface.id,
            Data::Link(format!("/sys/{path}")),
        );
        insert(
            &mut tree,
            format!("{path}/uevent"),
            interface.id,
            Data::Usb(interface),
        );
    }

    for device in devfs::global()?.devices() {
        let name = device
            .path
            .rsplit('/')
            .next()
            .ok_or(Error::InvalidArgument)?;
        let subsystem = device.subsystem();
        directory(&mut tree, &format!("class/{subsystem}"), 0);
        directory(&mut tree, &format!("devices/virtual/{subsystem}"), 0);
        let base = device.syspath();

        if subsystem == "input" {
            let index = name.strip_prefix("event").unwrap_or(name);
            let parent = base.rsplit_once('/').ok_or(Error::InvalidArgument)?.0;
            directory(&mut tree, parent, device.id);

            for child in ["id", "capabilities"] {
                directory(&mut tree, &format!("{parent}/{child}"), device.id);
            }

            for attribute in [
                "name",
                "properties",
                "id/bustype",
                "id/vendor",
                "id/product",
                "id/version",
                "capabilities/ev",
                "capabilities/key",
                "capabilities/rel",
                "capabilities/abs",
                "capabilities/msc",
                "capabilities/led",
            ] {
                insert(
                    &mut tree,
                    format!("{parent}/{attribute}"),
                    device.id,
                    Data::InputAttribute(device.clone(), attribute),
                );
            }
            insert(
                &mut tree,
                format!("{parent}/subsystem"),
                device.id,
                Data::Link(String::from("/sys/class/input")),
            );
            insert(
                &mut tree,
                format!("{parent}/uevent"),
                device.id,
                Data::InputParent(device.clone()),
            );
            insert(
                &mut tree,
                format!("class/input/input{index}"),
                device.id,
                Data::Link(format!("/sys/{parent}")),
            );
        }
        directory(&mut tree, &base, device.id);

        if let DeviceNodeKind::Block {
            sectors,
            identity,
            partition,
        } = &device.kind
        {
            insert(
                &mut tree,
                format!("{base}/size"),
                device.id,
                Data::File(format!("{sectors}\n").into_bytes()),
            );

            if let Some(partition) = partition {
                for (attribute, value) in [
                    ("partition", partition.number as u64),
                    ("start", partition.start),
                ] {
                    insert(
                        &mut tree,
                        format!("{base}/{attribute}"),
                        device.id,
                        Data::File(format!("{value}\n").into_bytes()),
                    );
                }
            } else {
                if let Some(identity) = identity {
                    for (attribute, bytes) in [
                        ("serial", identity.serial.as_slice()),
                        ("model", identity.model.as_slice()),
                        ("firmware_rev", identity.firmware_rev.as_slice()),
                    ] {
                        let bytes = bytes
                            .split(|byte| *byte == 0)
                            .next()
                            .unwrap_or_default()
                            .trim_ascii();

                        if !bytes.is_empty()
                            && bytes
                                .iter()
                                .all(|byte| *byte == b' ' || byte.is_ascii_graphic())
                        {
                            let mut value = bytes.to_vec();
                            value.push(b'\n');
                            insert(
                                &mut tree,
                                format!("{base}/{attribute}"),
                                device.id,
                                Data::File(value),
                            );
                        }
                    }
                    if identity.namespace_id != 0 {
                        insert(
                            &mut tree,
                            format!("{base}/nsid"),
                            device.id,
                            Data::File(format!("{}\n", identity.namespace_id).into_bytes()),
                        );
                    }
                }

                insert(
                    &mut tree,
                    format!("block/{name}"),
                    device.id,
                    Data::Link(format!("/sys/{base}")),
                );
            }
        }
        insert(
            &mut tree,
            format!("{base}/subsystem"),
            device.id,
            Data::Link(format!("/sys/class/{subsystem}")),
        );
        let (major, minor) = device.numbers();
        insert(
            &mut tree,
            format!("{base}/dev"),
            device.id,
            Data::File(format!("{major}:{minor}\n").into_bytes()),
        );
        insert(
            &mut tree,
            format!("class/{subsystem}/{name}"),
            device.id,
            Data::Link(format!("/sys/{base}")),
        );
        insert(
            &mut tree,
            format!(
                "dev/{}/{major}:{minor}",
                if device.is_block() { "block" } else { "char" }
            ),
            device.id,
            Data::Link(format!("/sys/{base}")),
        );
        insert(
            &mut tree,
            format!("{base}/uevent"),
            device.id,
            Data::Uevent(device),
        );
    }

    Ok(tree)
}

impl Sysfs {
    /// Creates a live view of the native device registry.
    pub fn new() -> Result<Arc<Self>> {
        let filesystem = Arc::new(Self {
            id: FilesystemId::allocate(),
            root: Once::new(),
            nodes: VnodeCache::new(),
        });
        let root = filesystem.node("", tree()?.as_ref())?;
        filesystem.root.call_once(|| root);

        Ok(filesystem)
    }

    /// Creates or reuses the vnode for an entry in a pinned tree snapshot.
    fn node(self: &Arc<Self>, path: &str, tree: &Tree) -> Result<Vnode> {
        let entry = tree.get(path).ok_or(Error::NotFound)?;
        let id = entry.id;
        self.nodes.get_or_create(id, || {
            Ok(Vnode::new(
                VnodeKey {
                    filesystem: self.id,
                    node: NodeId::new(id),
                },
                entry.data.kind(),
                Box::new(SysNode {
                    filesystem: Arc::downgrade(self),
                    path: String::from(path),
                    id,
                }),
            ))
        })
    }
}

impl FileSystem for Sysfs {
    /// Returns the filesystem identity used in vnode keys.
    fn id(&self) -> FilesystemId {
        self.id
    }

    /// Returns the filesystem type reported in the mount table.
    fn name(&self) -> &str {
        "sysfs"
    }

    /// Pins the root vnode created during filesystem initialization.
    fn root(&self) -> Vnode {
        self.root.get().cloned().expect("sysfs root initialized")
    }

    /// Reports the sysfs type and page-sized allocation unit.
    fn statfs(&self) -> StatFs {
        StatFs {
            filesystem_type: 0x62656572,
            block_size: crate::mem::PAGE_SIZE,
            ..StatFs::default()
        }
    }
}

impl SysNode {
    /// Finds this vnode's incarnation in the supplied tree snapshot.
    fn entry<'a>(&self, tree: &'a Tree) -> Result<&'a Entry> {
        tree.get(&self.path)
            .filter(|entry| entry.id == self.id)
            .ok_or(Error::NotFound)
    }

    /// Pins the sysfs view for vnode construction.
    fn filesystem(&self) -> Result<Arc<Sysfs>> {
        self.filesystem.upgrade().ok_or(Error::Io)
    }
}

impl VnodeOps for SysNode {
    /// Exposes the private node type for checked downcasts.
    fn as_any(&self) -> &dyn Any {
        self
    }

    /// Bypasses caching because hotplug replaces directory snapshots independently.
    fn cache_names(&self) -> bool {
        false
    }

    /// Reports the kind and permissions of the current node incarnation.
    fn getattr(&self, vnode: &Vnode) -> Result<VnodeAttr> {
        let tree = tree()?;
        let entry = self.entry(&tree)?;
        let kind = entry.data.kind();

        Ok(VnodeAttr {
            uid: 0,
            gid: 0,
            key: vnode.key(),
            kind,
            size: 0,
            links: if kind == VnodeKind::Directory { 2 } else { 1 },
            mode: match entry.data {
                Data::Directory => 0o555,
                Data::Link(_) => 0o777,
                Data::Uevent(_) | Data::InputParent(_) | Data::Usb(_) => 0o644,
                _ => 0o444,
            },
            accessed_ns: 0,
            modified_ns: 0,
            changed_ns: 0,
        })
    }

    /// Checks that the incarnation is still live and verifies uevent write access.
    fn open(&self, _vnode: &Vnode, flags: u32) -> Result<usize> {
        let tree = tree()?;
        let entry = self.entry(&tree)?;

        if OpenFlags::from_bits_retain(flags).contains(OpenFlags::WRITE)
            && !matches!(
                entry.data,
                Data::Uevent(_) | Data::InputParent(_) | Data::Usb(_)
            )
        {
            return Err(Error::ReadOnly);
        }

        Ok(0)
    }

    /// Finds a named child within a pinned tree snapshot.
    fn lookup(&self, _directory: &Vnode, name: &[u8]) -> Result<Vnode> {
        super::path::validate_leaf_name(name)?;
        let name = core::str::from_utf8(name).map_err(|_| Error::NotFound)?;
        let tree = tree()?;

        if !matches!(self.entry(&tree)?.data, Data::Directory) {
            return Err(Error::NotDirectory);
        }

        let path = if self.path.is_empty() {
            String::from(name)
        } else {
            format!("{}/{name}", self.path)
        };

        self.filesystem()?.node(&path, &tree)
    }

    /// Resolves the parent implied by this entry's canonical namespace path.
    fn parent(&self, _vnode: &Vnode) -> Result<Vnode> {
        self.filesystem()?.node(
            self.path.rsplit_once('/').map_or("", |(parent, _)| parent),
            tree()?.as_ref(),
        )
    }

    /// Enumerates children from one tree snapshot using positional cookies.
    fn readdir(
        &self,
        _directory: &Vnode,
        cursor: u64,
        maximum: usize,
    ) -> Result<(Vec<DirEntry>, u64)> {
        let tree = tree()?;

        if !matches!(self.entry(&tree)?.data, Data::Directory) {
            return Err(Error::NotDirectory);
        }

        let filesystem = self.filesystem()?.id;
        let parent = self.path.rsplit_once('/').map_or("", |(parent, _)| parent);
        let prefix = if self.path.is_empty() {
            String::new()
        } else {
            format!("{}/", self.path)
        };

        let children = tree
            .range::<str, _>((
                core::ops::Bound::Included(prefix.as_str()),
                core::ops::Bound::Unbounded,
            ))
            .take_while(|(path, _)| path.starts_with(&prefix))
            .filter_map(|(path, entry)| {
                let name = &path[prefix.len()..];
                (!name.is_empty() && !name.contains('/')).then_some((name.as_bytes(), entry))
            });
        let fixed = [(b".".as_slice(), self.path.as_str()), (b"..", parent)];
        let fixed = fixed.into_iter().map(|(name, path)| {
            tree.get(path)
                .map(|entry| (name, entry))
                .ok_or(Error::NotFound)
        });

        let mut entries = Vec::new();
        let mut next = cursor;

        for (index, child) in fixed
            .chain(children.map(Ok))
            .enumerate()
            .skip(cursor as usize)
            .take(maximum)
        {
            let (name, entry) = child?;
            next = index as u64 + 1;
            entries.push(DirEntry {
                name: name.into(),
                key: VnodeKey {
                    filesystem,
                    node: NodeId::new(entry.id),
                },
                kind: entry.data.kind(),
                offset: next,
            });
        }

        Ok((entries, next))
    }

    /// Renders current device metadata or reads an input attribute through its driver.
    fn read_at(&self, _vnode: &Vnode, offset: u64, sink: &mut IoSink<'_>) -> Result<usize> {
        let tree = tree()?;
        let entry = self.entry(&tree)?;

        if matches!(entry.data, Data::Directory) {
            return Err(Error::IsDirectory);
        }

        let bytes = match &entry.data {
            Data::InputAttribute(device, attribute) => device.input_attribute(attribute)?,
            _ => entry.data.bytes(),
        };
        read_snapshot(&bytes, offset, sink)
    }

    /// Validates a synthetic uevent request and broadcasts it for this entry.
    fn write_at(&self, _vnode: &Vnode, offset: u64, source: &IoSource<'_>) -> Result<usize> {
        if offset != 0 || source.is_empty() || source.len() > 256 {
            return Err(Error::InvalidArgument);
        }

        let tree = tree()?;
        let entry = self.entry(&tree)?;
        let mut bytes = alloc::vec![0; source.len()];
        source
            .load(0, &mut bytes)
            .map_err(|_| Error::InvalidArgument)?;
        let text = core::str::from_utf8(&bytes)
            .map_err(|_| Error::InvalidArgument)?
            .trim();
        let (action, uuid) = if let Some((action, uuid)) = text.split_once(' ') {
            if uuid.len() != 36
                || !uuid.bytes().enumerate().all(|(i, b)| {
                    if matches!(i, 8 | 13 | 18 | 23) {
                        b == b'-'
                    } else {
                        b.is_ascii_hexdigit()
                    }
                })
            {
                return Err(Error::InvalidArgument);
            }
            (action, Some(uuid))
        } else {
            (text, Some("0"))
        };

        if !matches!(
            action,
            "add" | "remove" | "change" | "move" | "online" | "offline" | "bind" | "unbind"
        ) {
            return Err(Error::InvalidArgument);
        }

        match &entry.data {
            Data::Uevent(device) => emit_full(action, device, false, uuid),
            Data::InputParent(device) => emit_full(action, device, true, uuid),
            Data::Usb(interface) => emit_usb(action, *interface, uuid),
            _ => return Err(Error::ReadOnly),
        }

        Ok(bytes.len())
    }

    /// Copies the target encoded in a live sysfs link.
    fn readlink(&self, _vnode: &Vnode) -> Result<Box<[u8]>> {
        let tree = tree()?;

        match &self.entry(&tree)?.data {
            Data::Link(path) => Ok(path.as_bytes().into()),
            _ => Err(Error::InvalidArgument),
        }
    }
}
