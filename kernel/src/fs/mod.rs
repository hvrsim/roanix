//! Vnode-based virtual filesystem contracts and native implementations.
//!
//! Starts with an in-memory bootstrap root and driver-owned devtmpfs. A disk root
//! replaces that tree only after VFS validation and preparation of its volatile
//! mounts. Device files remain owned by devtmpfs across the switch.

extern crate alloc;

pub(crate) mod advisory;
mod cache;
pub mod cgroupfs;
pub mod devfs;
pub mod error;
mod ext4;
mod fat32;
mod fifo;
pub mod file;
mod io;
mod location;
pub(crate) mod namecache;
mod namespace;
pub mod partition;
pub mod path;
pub mod procfs;
mod syscall;
pub mod sysfs;
pub mod tmpfs;
pub mod vfs;
pub mod vnode;

use log::debug;

pub use error::{Error, Result};
pub use file::{FileRef, OpenFile, OpenFlags, SeekFrom};
pub(crate) use vfs::{
    PathAnchor, create_dir_at, link_at, open_at, rename_at, resolve_at, root_anchor, symlink_at,
    unlink_at,
};
pub use vfs::{
    create_dir, create_file, link, lookup, lookup_nofollow, mount, open, remove_dir, rename,
    statfs, symlink, sync_all, unlink, unmount,
};
pub use vnode::{
    CreateKind, DirEntry, FileSystem, FileSystemRef, FilesystemId, IoctlContext, NodeId,
    PollEvents, SetAttr, StatFs, Vnode, VnodeAttr, VnodeKey, VnodeKind,
};

/// Mounts a block-backed filesystem by source basename or `/dev/...` path.
pub fn mount_block(source: &str, target: &[u8], filesystem: &str, read_only: bool) -> Result<()> {
    let name = source.strip_prefix("/dev/").unwrap_or(source);

    if name.is_empty() || name.as_bytes().contains(&b'/') {
        return Err(Error::InvalidArgument);
    }

    let device = crate::device::block::find(name).map_err(Error::from)?;
    mount_block_device(device, source, target, filesystem, read_only)
}

/// Mounts a resolved block device and retains its original source in mount metadata.
pub(crate) fn mount_block_device(
    device: alloc::sync::Arc<crate::device::block::BlockDevice>,
    source: &str,
    target: &[u8],
    filesystem: &str,
    read_only: bool,
) -> Result<()> {
    let mounted: FileSystemRef = match filesystem {
        "ext4" => ext4::Ext4::new(device, read_only)?,
        "fat32" | "vfat" => fat32::Fat32::new(device, read_only)?,
        _ => return Err(Error::Unsupported),
    };

    if target == b"/" {
        validate_system_root(&mounted)?;
        let device: FileSystemRef = devfs::global()?.clone();
        let mounts = core::iter::once((b"/dev".as_slice(), device)).chain(runtime_mounts()?);
        vfs::replace_root(mounted, source.as_bytes(), mounts)?;
    } else {
        vfs::mount_with_source(target, mounted, Some(source.as_bytes()))?;
    }

    Ok(())
}

/// Sets up volatile mounts for a system running directly from the initramfs.
pub fn prepare_runtime_root() -> Result<()> {
    vfs::mount_batch(runtime_mounts()?)
}

/// Prepares the separate runtime, temporary, and shared-memory mounts.
fn runtime_mounts() -> Result<[vfs::MountSpec; 3]> {
    Ok([
        (b"/tmp", runtime_tmpfs(0o1777)?),
        (b"/run", runtime_tmpfs(0o755)?),
        (b"/dev/shm", runtime_tmpfs(0o1777)?),
    ])
}

/// Creates a volatile filesystem with the requested root directory permissions.
fn runtime_tmpfs(mode: u16) -> Result<FileSystemRef> {
    let filesystem: FileSystemRef = tmpfs::Tmpfs::new()?;
    filesystem.root().setattr(SetAttr {
        mode: Some(mode),
        ..Default::default()
    })?;

    Ok(filesystem)
}

/// Rejects arbitrary disk volumes before the initramfs is discarded.
fn validate_system_root(filesystem: &FileSystemRef) -> Result<()> {
    let root = filesystem.root();

    for directory in [b"dev".as_slice(), b"etc", b"run", b"tmp", b"usr"] {
        if root.lookup(directory)?.kind() != VnodeKind::Directory {
            return Err(Error::NotDirectory);
        }
    }

    if vfs::lookup_in_filesystem(filesystem, b"/sbin")?.kind() != VnodeKind::Directory {
        return Err(Error::NotDirectory);
    }

    let etc = root.lookup(b"etc")?;

    if etc.lookup(b"roanix-root")?.kind() != VnodeKind::Regular {
        return Err(Error::InvalidArgument);
    }

    Ok(())
}

/// Initializes the VFS with kernel-owned root and device filesystems.
pub fn init() {
    let filesystem = tmpfs::Tmpfs::new().expect("fs: failed to create root tmpfs");
    vfs::init_root(filesystem).expect("fs: failed to mount root filesystem");
    devfs::mount_global().expect("fs: failed to mount devfs");
    crate::sys::klog::register_device().expect("fs: failed to publish /dev/kmsg");
    debug!("mounted kernel tmpfs on / and devtmpfs on /dev");
}
