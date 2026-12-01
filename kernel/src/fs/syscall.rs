//! Filesystem syscall implementations.
//!
//! These entry points translate fixed-width userspace records to VFS operations.
//! Pathnames retain their original bytes. Directory-relative operations pin the
//! directory description and copy path or transfer metadata before using it.
//! Shared directory offsets advance only after the result is delivered.

use alloc::vec::Vec;
use core::{mem::size_of, time::Duration};

use crate::{
    fs::{
        self, IoctlContext, OpenFlags, PathAnchor, PollEvents, SeekFrom, Vnode, VnodeAttr,
        VnodeKind, vnode::FileTimes,
    },
    mem::{IoSink, IoSource, IoVector, VirtAddr},
    proc::{
        self, Descriptor, PipeEnd, PipeError, Process,
        credentials::{Credentials, INVALID_ID},
    },
    sys::{
        clock,
        event::{Event, EventListener},
    },
    syscall::{
        Errno, Result, current_process, map_fs_error, map_memory_error, map_process_error,
        read_user_path,
    },
};

use super::advisory::{F_GETLK, F_OFD_GETLK, F_OFD_SETLK, F_OFD_SETLKW, F_SETLK, F_SETLKW};

const MAX_IO_SIZE: usize = 16 * 1024 * 1024;
const MAX_IOV: usize = 1024;
const MAX_IOCTL_SIZE: usize = 4096;

const O_ACCMODE: u64 = 0o3;
const O_WRONLY: u64 = 0o1;
const O_RDWR: u64 = 0o2;
const O_CREAT: u64 = 0o100;
const O_EXCL: u64 = 0o200;
const O_NOCTTY: u64 = 0o400;
const O_TRUNC: u64 = 0o1000;
const O_APPEND: u64 = 0o2000;
const O_NONBLOCK: u64 = 0o4000;
const O_LARGEFILE: u64 = 0o100000;
const O_DIRECTORY: u64 = 0o200000;
const O_NOFOLLOW: u64 = 0o400000;
const O_CLOEXEC: u64 = 0o2000000;
const O_PATH: u64 = 0o10000000;
const FD_CLOEXEC: u64 = 1;

const F_DUPFD: u64 = 0;
const F_GETFD: u64 = 1;
const F_SETFD: u64 = 2;
const F_GETFL: u64 = 3;
const F_SETFL: u64 = 4;
const F_DUPFD_CLOEXEC: u64 = 1030;

const PIPE_CLOEXEC: u64 = O_CLOEXEC;
const PIPE_NONBLOCK: u64 = O_NONBLOCK;
const AT_FDCWD: i32 = -100;
const AT_SYMLINK_NOFOLLOW: u64 = 0x100;
const AT_REMOVEDIR: u64 = 0x200;
const AT_EACCESS: u64 = 0x200;
const AT_SYMLINK_FOLLOW: u64 = 0x400;
const AT_NO_AUTOMOUNT: u64 = 0x800;
const AT_EMPTY_PATH: u64 = 0x1000;
const USER_DIRENT_SIZE: usize = 280;
const NSEC_PER_SEC: i64 = 1_000_000_000;
const UTIME_NOW: i64 = (1 << 30) - 1;
const UTIME_OMIT: i64 = (1 << 30) - 2;

const SEEK_SET: u64 = 0;
const SEEK_CUR: u64 = 1;
const SEEK_END: u64 = 2;

/// Userspace `stat` record layout.
#[derive(Clone, Copy)]
struct UserStat {
    device: u64,
    inode: u64,
    mode: u32,
    kind: u32,
    links: u64,
    size: u64,
    accessed_ns: i64,
    modified_ns: i64,
    changed_ns: i64,
    rdev: u64,
    uid: u32,
    gid: u32,
}

impl UserStat {
    /// Builds the record reported for a descriptor with no filesystem identity.
    fn anonymous(mode: u32, kind: u32) -> Self {
        Self {
            device: 0,
            inode: 0,
            mode,
            kind,
            links: 1,
            size: 0,
            accessed_ns: 0,
            modified_ns: 0,
            changed_ns: 0,
            rdev: 0,
            uid: 0,
            gid: 0,
        }
    }
}

/// One decoded userspace poll request and its output readiness bits.
#[derive(Clone, Copy)]
struct UserPollFd {
    fd: i32,
    events: i16,
    revents: i16,
}

/// Resolved syscall input carrying a VFS anchor or an anonymous descriptor identity.
enum AtPath {
    Vfs { base: PathAnchor, path: Vec<u8> },
    Pipe,
    Anonymous,
    Socket(usize),
}

/// Controls which descriptors may replace an empty pathname.
#[derive(Clone, Copy)]
enum EmptyPath {
    Reject,
    AllowVfs,
    AllowAny,
}

crate::syscall_handler! {
    /// Opens a path relative to a directory descriptor or the namespace root.
    syscall_file_openat(
        _frame,
        dirfd: i32 = 0,
        path: u64 = 1,
        flags: u64 = 2,
        mode: u64 = 3,
    ) {
        let process = current_process()?;
        file_open_at(&process, dirfd, path, flags, mode)
    }
}

crate::syscall_handler! {
    /// Removes a descriptor and releases its reference to the open description.
    syscall_file_close(_frame, fd: i32 = 0) {
        if current_process()?.close_descriptor(fd) {
            Ok(0)
        } else {
            Err(Errno::BadFileDescriptor)
        }
    }
}

crate::syscall_handler! {
    /// Flushes pending data and metadata for an open file or directory.
    syscall_file_fsync(_frame, fd: i32 = 0) {
        let process = current_process()?;
        let Descriptor::File(file) = process.descriptor(fd).ok_or(Errno::BadFileDescriptor)? else {
            return Err(Errno::Invalid);
        };

        if file.is_path() {
            return Err(Errno::BadFileDescriptor);
        }

        file.vnode().fsync().map_err(map_fs_error)?;
        Ok(0)
    }
}

crate::syscall_handler! {
    /// Changes the length of an open regular file without moving its offset.
    syscall_file_ftruncate(_frame, fd: i32 = 0, length: i64 = 1) {
        let length = u64::try_from(length).map_err(|_| Errno::Invalid)?;
        let process = current_process()?;
        let Descriptor::File(file) = process.descriptor(fd).ok_or(Errno::BadFileDescriptor)? else {
            return Err(Errno::Invalid);
        };

        if file.is_path() {
            return Err(Errno::BadFileDescriptor);
        }

        if !file.flags().contains(OpenFlags::WRITE) || file.vnode().kind() != VnodeKind::Regular {
            return Err(Errno::Invalid);
        }

        file.vnode().truncate(length).map_err(map_fs_error)?;
        file.path_anchor().notify_parent(crate::proc::inotify::IN_MODIFY);

        Ok(0)
    }
}

crate::syscall_handler! {
    /// Reads up to the transfer limit into userspace.
    syscall_file_read(_frame, fd: i32 = 0, buffer: u64 = 1, size: u64 = 2) {
        let process = current_process()?;
        let descriptor = process.descriptor(fd).ok_or(Errno::BadFileDescriptor)?;

        if matches!(&descriptor, Descriptor::File(file) if file.is_path()) {
            return Err(Errno::BadFileDescriptor);
        }

        let size = clamped_io_size(size);

        if size == 0 {
            validate_empty_io(&descriptor, false)?;
            return Ok(0);
        }
        check_terminal_job_control(&process, &descriptor, false)?;
        let address_space = process.address_space();
        let mut sink = IoSink::user(&address_space, VirtAddr::new(buffer), size)
            .map_err(map_memory_error)?;
        let read = descriptor_read(&descriptor, &mut sink)?;

        Ok(read as u64)
    }
}

crate::syscall_handler! {
    /// Writes up to the transfer limit from userspace.
    syscall_file_write(_frame, fd: i32 = 0, buffer: u64 = 1, size: u64 = 2) {
        let process = current_process()?;
        let descriptor = process.descriptor(fd).ok_or(Errno::BadFileDescriptor)?;

        if matches!(&descriptor, Descriptor::File(file) if file.is_path()) {
            return Err(Errno::BadFileDescriptor);
        }

        let size = clamped_io_size(size);

        if size == 0 {
            validate_empty_io(&descriptor, true)?;
            return Ok(0);
        }
        check_terminal_job_control(&process, &descriptor, true)?;
        let address_space = process.address_space();
        let source = IoSource::user(&address_space, VirtAddr::new(buffer), size)
            .map_err(map_memory_error)?;
        let written = descriptor_write(&descriptor, &source)?;

        Ok(written as u64)
    }
}

crate::syscall_handler! {
    /// Validates an iovec array and writes through a single logical source.
    syscall_file_writev(_frame, fd: i32 = 0, vectors: u64 = 1, count: i32 = 2) {
        let count = usize::try_from(count).map_err(|_| Errno::Invalid)?;

        if count > MAX_IOV {
            return Err(Errno::Invalid);
        }

        let process = current_process()?;
        let descriptor = process.descriptor(fd).ok_or(Errno::BadFileDescriptor)?;

        if matches!(&descriptor, Descriptor::File(file) if file.is_path()) {
            return Err(Errno::BadFileDescriptor);
        }

        if count == 0 {
            validate_empty_io(&descriptor, true)?;
            return Ok(0);
        }

        let space = process.address_space();
        let metadata = IoSource::user(&space, VirtAddr::new(vectors), count * 16)
            .map_err(map_memory_error)?;
        let mut segments = Vec::new();
        segments.try_reserve_exact(count).map_err(|_| Errno::OutOfMemory)?;
        let mut total = 0usize;

        for index in 0..count {
            let mut record = [0u8; 16];
            metadata.load(index * 16, &mut record).map_err(map_memory_error)?;
            let address = u64::from_ne_bytes(record[..8].try_into().unwrap());
            let length = u64::from_ne_bytes(record[8..].try_into().unwrap()) as usize;
            total = total.checked_add(length).filter(|total| *total <= isize::MAX as usize)
                .ok_or(Errno::Invalid)?;
            if length != 0 {
                segments.push(IoVector { address: VirtAddr::new(address), end: total });
            }
        }

        if total == 0 {
            validate_empty_io(&descriptor, true)?;
            return Ok(0);
        }
        check_terminal_job_control(&process, &descriptor, true)?;
        let source = IoSource::vectored(&space, &segments).map_err(map_memory_error)?;
        let bounded = source.slice(0, total.min(MAX_IO_SIZE)).map_err(map_memory_error)?;

        Ok(descriptor_write(&descriptor, &bounded)? as u64)
    }
}

crate::syscall_handler! {
    /// Moves a file cursor using the userspace seek origin.
    syscall_file_seek(_frame, fd: i32 = 0, offset: i64 = 1, whence: u64 = 2) {
        let process = current_process()?;
        let descriptor = process.descriptor(fd).ok_or(Errno::BadFileDescriptor)?;
        let Descriptor::File(file) = descriptor else {
            return Err(Errno::IllegalSeek);
        };

        let from = match whence {
            SEEK_SET if offset >= 0 => SeekFrom::Start(offset as u64),
            SEEK_SET => return Err(Errno::Invalid),
            SEEK_CUR => SeekFrom::Current(offset),
            SEEK_END => SeekFrom::End(offset),
            _ => return Err(Errno::Invalid),
        };
        file.seek(from).map_err(map_fs_error)
    }
}

crate::syscall_handler! {
    /// Validates the ABI data and invokes an open device context.
    syscall_file_ioctl(_frame, fd: i32 = 0, request: u64 = 1, argument: u64 = 2) {
        let process = current_process()?;
        let descriptor = process.descriptor(fd).ok_or(Errno::BadFileDescriptor)?;
        let Descriptor::File(file) = descriptor else {
            return Err(Errno::NotTty);
        };

        if file.is_path() {
            return Err(Errno::BadFileDescriptor);
        }

        let spec = crate::device::tty::ioctl_spec(request);

        if spec.size > MAX_IOCTL_SIZE {
            return Err(Errno::Invalid);
        }

        let mut bytes = zeroed_bytes(spec.size)?;

        if spec.input && spec.size != 0 {
            process
                .address_space()
                .read_user(VirtAddr::new(argument), &mut bytes)
                .map_err(map_memory_error)?;
        }

        if request == crate::device::tty::TIOCSPGRP {
            let group =
                i32::from_ne_bytes(bytes.as_slice().try_into().map_err(|_| Errno::Invalid)?);
            if group <= 0 || !proc::process_group_in_session(group as usize, process.session()) {
                return Err(Errno::Permission);
            }
        }

        if request == crate::device::tty::TIOCSCTTY
            && process
                .controlling_tty_key()
                .is_some_and(|key| key != file.vnode().key())
        {
            return Err(Errno::Access);
        }

        let result = file
            .ioctl(ioctl_context(&process)?, request, argument, &mut bytes)
            .map_err(|error| match error {
                // A filesystem that does not implement an ioctl treats the
                // request as inappropriate for the object. POSIX reports that
                // as ENOTTY - reporting ENOTSUP instead makes every probe of
                // a plain file look like a hard failure to libc.
                fs::Error::Unsupported => Errno::NotTty,
                other => map_fs_error(other),
            })?;
        match request {
            crate::device::tty::TIOCSCTTY => process.set_controlling_tty(file.clone()),
            crate::device::tty::TIOCNOTTY if process.session() == process.pid() => {
                proc::clear_session_controlling_tty(process.session(), file.vnode().key());
            }
            crate::device::tty::TIOCNOTTY => process.clear_controlling_tty(file.vnode().key()),
            _ => {}
        }

        if spec.output && spec.size != 0 {
            process
                .address_space()
                .write_user(VirtAddr::new(argument), &bytes)
                .map_err(map_memory_error)?;
        }

        Ok(result)
    }
}

crate::syscall_handler! {
    /// Duplicates a descriptor into a free slot at or above the requested minimum.
    syscall_file_dup(_frame, fd: i32 = 0, minimum: u64 = 1, flags: u64 = 2) {
        if flags & !O_CLOEXEC != 0 {
            return Err(Errno::Invalid);
        }

        let minimum = usize::try_from(minimum).map_err(|_| Errno::Invalid)?;
        current_process()?
            .duplicate_descriptor(fd, minimum, flags & O_CLOEXEC != 0)
            .map(|fd| fd as u64)
            .map_err(map_process_error)
    }
}

crate::syscall_handler! {
    /// Installs a duplicate into the requested descriptor slot.
    syscall_file_dup2(_frame, old_fd: i32 = 0, new_fd: i32 = 1, flags: u64 = 2) {
        if flags & !O_CLOEXEC != 0 || (old_fd == new_fd && flags != 0) {
            return Err(Errno::Invalid);
        }
        current_process()?
            .duplicate_descriptor_to(old_fd, new_fd, flags & O_CLOEXEC != 0)
            .map(|fd| fd as u64)
            .map_err(map_process_error)
    }
}

crate::syscall_handler! {
    /// Changes the file-creation mode mask and returns its previous value.
    syscall_file_umask(_frame, mask: u64 = 0) {
        let process = current_process()?;

        Ok(u64::from(process.set_umask(mask as u16)))
    }
}

crate::syscall_handler! {
    /// Detaches a mount, following a final symbolic link if present.
    syscall_file_umount(_frame, path: u64 = 0) {
        let process = current_process()?;

        if !process.credentials().is_root() {
            return Err(Errno::Permission);
        }

        let path = read_user_path(&process, path)?;
        fs::unmount(&path, true).map_err(map_fs_error)?;

        Ok(0)
    }
}

crate::syscall_handler! {
    /// Detaches a mount without following a final symbolic link.
    syscall_file_umount_nofollow(_frame, path: u64 = 0) {
        let process = current_process()?;

        if !process.credentials().is_root() {
            return Err(Errno::Permission);
        }

        let path = read_user_path(&process, path)?;
        fs::unmount(&path, false).map_err(map_fs_error)?;

        Ok(0)
    }
}

crate::syscall_handler! {
    /// Serializes filesystem statistics for a path or descriptor.
    syscall_file_statfs(_frame, dirfd: i32 = 0, path: u64 = 1, output: u64 = 2) {
        let process = current_process()?;
        let anchor = if path == 0 {
            match process.descriptor(dirfd).ok_or(Errno::BadFileDescriptor)? {
                Descriptor::File(file) => file.path_anchor(),
                _ => return Err(Errno::NotSupported),
            }
        } else {
            let AtPath::Vfs { base, path } =
                resolve_at_path(&process, dirfd, path, EmptyPath::Reject)?
            else {
                return Err(Errno::BadFileDescriptor);
            };
            fs::resolve_at(&process.credentials(), &base, &path, true).map_err(map_fs_error)?
        };

        let filesystem = anchor.filesystem();
        let stats = filesystem.statfs();

        if stats.block_size == 0 {
            return Err(Errno::NotSupported);
        }

        let blocks = stats.total_bytes / stats.block_size;
        let free = blocks.saturating_sub(stats.used_bytes.div_ceil(stats.block_size));

        // Native, fixed-width ABI. No libc structure layout or padding crosses
        // the kernel boundary. Unprivileged users have no separate block quota.
        let record = [
            stats.filesystem_type,
            stats.block_size,
            blocks,
            free,
            free,
            stats.total_nodes,
            stats.total_nodes.saturating_sub(stats.used_nodes),
            filesystem.id().get(),
            fs::path::MAX_NAME_LEN as u64,
            u64::from(filesystem.read_only()),
        ];
        let mut bytes = [0u8; 80];

        for (word, value) in bytes.as_chunks_mut::<8>().0.iter_mut().zip(record) {
            word.copy_from_slice(&value.to_ne_bytes());
        }

        process
            .address_space()
            .write_user(VirtAddr::new(output), &bytes)
            .map_err(map_memory_error)?;

        Ok(0)
    }
}

crate::syscall_handler! {
    /// Validates the caller and attaches a supported filesystem.
    syscall_file_mount(
        _frame,
        source: u64 = 0,
        target: u64 = 1,
        filesystem: u64 = 2,
        flags: u64 = 3,
    ) {
        let process = current_process()?;

        if !process.credentials().is_root() {
            return Err(Errno::Permission);
        }

        let source = read_user_path(&process, source)?;
        let target = read_user_path(&process, target)?;
        let filesystem = read_user_path(&process, filesystem)?;

        mount_from_syscall(&process, &source, &target, &filesystem, flags).inspect_err(|error| {
            log::warn!(
                target: "mount",
                "mount failed: type=\"{}\" flags={flags:#x} error={error:?} (errno {}) source=\"{}\" target=\"{}\"",
                filesystem.escape_ascii(),
                *error as i64,
                source.escape_ascii(),
                target.escape_ascii(),
            );
        })?;

        Ok(0)
    }
}

/// Applies the mount policy for a privileged request with copied arguments.
fn mount_from_syscall(
    process: &Process,
    source: &[u8],
    target: &[u8],
    filesystem: &[u8],
    flags: u64,
) -> Result<()> {
    let source = core::str::from_utf8(source).map_err(|_| Errno::Invalid)?;
    let filesystem = core::str::from_utf8(filesystem).map_err(|_| Errno::Invalid)?;

    if target == b"/" && process.pid() != 1 {
        return Err(Errno::Permission);
    }

    match filesystem {
        "proc" => {
            // The proc view is intrinsically read-only, nodev, nosuid, and noexec.
            if flags & !0xf != 0 {
                return Err(Errno::Invalid);
            }

            let filesystem: fs::FileSystemRef = fs::procfs::Procfs::new().map_err(map_fs_error)?;
            fs::vfs::mount_with_source(target, filesystem, Some(source.as_bytes()))
                .map_err(map_fs_error)?;
        }
        "sysfs" | "cgroup2" => {
            if flags & !0xe != 0 {
                return Err(Errno::Invalid);
            }

            let filesystem: fs::FileSystemRef = if filesystem == "sysfs" {
                fs::sysfs::Sysfs::new().map_err(map_fs_error)?
            } else {
                fs::cgroupfs::Cgroupfs::global().map_err(map_fs_error)?
            };
            fs::vfs::mount_with_source(target, filesystem, Some(source.as_bytes()))
                .map_err(map_fs_error)?;
        }
        _ => {
            if flags & !1 != 0 {
                return Err(Errno::Invalid);
            }

            fs::mount_block(source, target, filesystem, flags & 1 != 0).map_err(map_fs_error)?;
        }
    }

    if target == b"/" {
        process.reset_cwd().map_err(map_process_error)?;
    }

    Ok(())
}

crate::syscall_handler! {
    /// Resolves and retains the process working directory.
    syscall_file_chdir(_frame, path: u64 = 0) {
        let process = current_process()?;
        let path = read_user_path(&process, path)?;
        process.set_cwd(&path).map_err(map_process_error)?;

        Ok(0)
    }
}

crate::syscall_handler! {
    /// Copies the absolute working-directory path with a trailing NUL.
    syscall_file_getcwd(_frame, buffer: u64 = 0, size: u64 = 1) {
        let size = usize::try_from(size).map_err(|_| Errno::Overflow)?;
        let process = current_process()?;
        let cwd = fs::vfs::working_directory_path(process.cwd_anchor()).map_err(map_fs_error)?;
        let required = cwd.len().checked_add(1).ok_or(Errno::Overflow)?;

        if size < required {
            return Err(Errno::Range);
        }

        let mut bytes = cwd;
        bytes.push(0);
        process
            .address_space()
            .write_user(VirtAddr::new(buffer), &bytes)
            .map_err(map_memory_error)?;
        Ok(buffer)
    }
}

crate::syscall_handler! {
    /// Checks directory-relative access using the selected credentials.
    syscall_file_accessat(
        _frame,
        dirfd: i32 = 0,
        path: u64 = 1,
        mode: u64 = 2,
        flags: u64 = 3,
    ) {
        let process = current_process()?;
        file_access_at(&process, dirfd, path, mode, flags)
    }
}

crate::syscall_handler! {
    /// Encodes metadata for a directory-relative path or a descriptor.
    syscall_file_statat(
        _frame,
        dirfd: i32 = 0,
        path: u64 = 1,
        flags: u64 = 2,
        output: u64 = 3,
    ) {
        let process = current_process()?;
        file_stat_at(&process, dirfd, path, flags, output)
    }
}

crate::syscall_handler! {
    /// Queries or changes descriptor flags and shared open status.
    syscall_file_fcntl(_frame, fd: i32 = 0, request: u64 = 1, argument: u64 = 2) {
        let process = current_process()?;

        if !matches!(request, F_DUPFD | F_DUPFD_CLOEXEC | F_GETFD | F_SETFD | F_GETFL)
            && let Some(Descriptor::File(file)) = process.descriptor(fd)
            && file.is_path()
        {
            return Err(Errno::BadFileDescriptor);
        }

        match request {
            F_DUPFD | F_DUPFD_CLOEXEC => {
                let minimum = usize::try_from(argument).map_err(|_| Errno::Invalid)?;
                process
                    .duplicate_descriptor(fd, minimum, request == F_DUPFD_CLOEXEC)
                    .map(|fd| fd as u64)
                    .map_err(map_process_error)
            }
            F_GETFD => process
                .descriptor_close_on_exec(fd)
                .map(|value| if value { FD_CLOEXEC } else { 0 })
                .ok_or(Errno::BadFileDescriptor),
            F_SETFD => {
                if argument & !FD_CLOEXEC != 0 {
                    return Err(Errno::Invalid);
                }
                process
                    .set_descriptor_close_on_exec(fd, argument & FD_CLOEXEC != 0)
                    .then_some(0)
                    .ok_or(Errno::BadFileDescriptor)
            }
            F_GETFL => Ok(descriptor_open_flags(
                &process.descriptor(fd).ok_or(Errno::BadFileDescriptor)?, false,
            )),
            F_SETFL => {
                if argument & !(O_ACCMODE | O_APPEND | O_NONBLOCK) != 0 {
                    return Err(Errno::Invalid);
                }

                match process.descriptor(fd).ok_or(Errno::BadFileDescriptor)? {
                    Descriptor::File(file) => {
                        file.set_status_flags(argument & O_APPEND != 0, argument & O_NONBLOCK != 0)
                    }
                    Descriptor::Unix(socket) => socket.set_nonblocking(argument & O_NONBLOCK != 0),
                    Descriptor::Pipe(pipe) => pipe.set_nonblocking(argument & O_NONBLOCK != 0),
                    Descriptor::SignalFd(signal_fd) => {
                        signal_fd.set_nonblocking(argument & O_NONBLOCK != 0)
                    }
                    Descriptor::Epoll(_) => {}
                    Descriptor::Inotify(inotify) => {
                        inotify.set_nonblocking(argument & O_NONBLOCK != 0)
                    }
                    Descriptor::TimerFd(timer) => {
                        timer.set_nonblocking(argument & O_NONBLOCK != 0)
                    }
                    Descriptor::EventFd(counter) => counter.set_nonblocking(argument & O_NONBLOCK != 0),
                }

                Ok(0)
            }
            F_GETLK | F_SETLK | F_SETLKW | F_OFD_GETLK | F_OFD_SETLK | F_OFD_SETLKW => {
                super::advisory::fcntl(&process, fd, request, argument)
            }
            _ => Err(Errno::Invalid),
        }
    }
}

crate::syscall_handler! {
    /// Creates connected pipe endpoints and publishes their descriptor numbers.
    syscall_file_pipe(_frame, output: u64 = 0, flags: u64 = 1) {
        if flags & !(PIPE_CLOEXEC | PIPE_NONBLOCK) != 0 {
            return Err(Errno::Invalid);
        }

        let process = current_process()?;
        let close_on_exec = flags & PIPE_CLOEXEC != 0;
        let (reader, writer) = PipeEnd::pair();

        if flags & PIPE_NONBLOCK != 0 {
            reader.set_nonblocking(true);
            writer.set_nonblocking(true);
        }

        let read_fd = process
            .install_descriptor_value(Descriptor::Pipe(reader), close_on_exec)
            .map_err(map_process_error)?;
        let write_fd = match process
            .install_descriptor_value(Descriptor::Pipe(writer), close_on_exec)
            .map_err(map_process_error)
        {
            Ok(fd) => fd,
            Err(error) => {
                process.close_descriptor(read_fd);
                return Err(error);
            }
        };

        let mut bytes = [0u8; size_of::<i32>() * 2];
        bytes[..4].copy_from_slice(&read_fd.to_ne_bytes());
        bytes[4..].copy_from_slice(&write_fd.to_ne_bytes());

        if let Err(error) = process
            .address_space()
            .write_user(VirtAddr::new(output), &bytes)
            .map_err(map_memory_error)
        {
            process.close_descriptor(read_fd);
            process.close_descriptor(write_fd);
            return Err(error);
        }

        Ok(0)
    }
}

crate::syscall_handler! {
    /// Copies a directory batch before committing its shared cookie.
    syscall_file_readdir(_frame, fd: i32 = 0, buffer: u64 = 1, size: u64 = 2) {
        let process = current_process()?;
        let descriptor = process.descriptor(fd).ok_or(Errno::BadFileDescriptor)?;
        let Descriptor::File(file) = descriptor else {
            return Err(Errno::NotDirectory);
        };

        if file.is_path() {
            return Err(Errno::BadFileDescriptor);
        }

        let size = checked_io_size(size)?;
        let maximum = size / USER_DIRENT_SIZE;

        if maximum == 0 {
            return Err(Errno::Invalid);
        }
        file.read_directory(maximum, map_fs_error, |entries| {
            let output_size = entries.len() * USER_DIRENT_SIZE;

            if output_size == 0 {
                return Ok(0);
            }

            let mut output = zeroed_bytes(output_size)?;

            for (entry, record) in entries.iter().zip(output.as_chunks_mut::<USER_DIRENT_SIZE>().0) {
                record[..8].copy_from_slice(&entry.key.node.get().to_ne_bytes());
                record[8..16].copy_from_slice(&entry.offset.to_ne_bytes());
                record[16..18].copy_from_slice(&(USER_DIRENT_SIZE as u16).to_ne_bytes());
                record[18] = dirent_kind(entry.kind);
                let length = entry.name.len().min(fs::path::MAX_NAME_LEN);
                record[19..19 + length].copy_from_slice(&entry.name[..length]);
            }
            process
                .address_space()
                .write_user(VirtAddr::new(buffer), &output)
                .map_err(map_memory_error)?;
            Ok(output_size as u64)
        })
    }
}

crate::syscall_handler! {
    /// Copies a symbolic link target using the supplied directory anchor.
    syscall_file_readlinkat(
        _frame,
        dirfd: i32 = 0,
        path: u64 = 1,
        buffer: u64 = 2,
        size: u64 = 3,
    ) {
        let process = current_process()?;
        file_readlink_at(&process, dirfd, path, buffer, size)
    }
}

crate::syscall_handler! {
    /// Removes a name relative to a directory descriptor.
    syscall_file_unlinkat(_frame, dirfd: i32 = 0, path: u64 = 1, flags: u64 = 2) {
        let process = current_process()?;
        file_unlink_at(&process, dirfd, path, flags)
    }
}

crate::syscall_handler! {
    /// Creates a directory relative to a directory descriptor.
    syscall_file_mkdirat(_frame, dirfd: i32 = 0, path: u64 = 1, mode: u64 = 2) {
        let process = current_process()?;
        file_mkdir_at(&process, dirfd, path, mode)
    }
}

crate::syscall_handler! {
    /// Renames paths with independent source and target anchors.
    syscall_file_renameat(
        _frame,
        source_dirfd: i32 = 0,
        source: u64 = 1,
        target_dirfd: i32 = 2,
        target: u64 = 3,
    ) {
        let process = current_process()?;
        file_rename_at(&process, source_dirfd, source, target_dirfd, target)
    }
}

crate::syscall_handler! {
    /// Changes mode bits on the resolved path or descriptor.
    syscall_file_fchmodat(
        _frame,
        dirfd: i32 = 0,
        path: u64 = 1,
        mode: u64 = 2,
        flags: u64 = 3,
    ) {
        let process = current_process()?;
        file_chmod_at(&process, dirfd, path, mode, flags)
    }
}

crate::syscall_handler! {
    /// Applies explicit or clock-derived access and modification timestamps.
    syscall_file_utimensat(_frame, dirfd: i32 = 0, path: u64 = 1, times: u64 = 2, flags: u64 = 3) {
        let process = current_process()?;
        file_utimens_at(&process, dirfd, path, times, flags)
    }
}

crate::syscall_handler! {
    /// Links a source vnode into an independently anchored directory.
    syscall_file_linkat(
        _frame,
        source_dirfd: i32 = 0,
        source: u64 = 1,
        target_dirfd: i32 = 2,
        target: u64 = 3,
        flags: u64 = 4,
    ) {
        let process = current_process()?;
        file_link_at(
            &process,
            source_dirfd,
            source,
            target_dirfd,
            target,
            flags,
        )
    }
}

crate::syscall_handler! {
    /// Creates a symlink from a target supplied as userspace bytes.
    syscall_file_symlinkat(
        _frame,
        target: u64 = 0,
        dirfd: i32 = 1,
        path: u64 = 2,
    ) {
        let process = current_process()?;
        file_symlink_at(&process, target, dirfd, path)
    }
}

crate::syscall_handler! {
    /// Collects descriptor readiness and optionally waits for a change.
    syscall_file_poll(_frame, poll_fds: u64 = 0, count: u64 = 1, timeout_ms: i32 = 2) {
        const POLL_FD_SIZE: usize = size_of::<i32>() + size_of::<i16>() * 2;
        const POLL_INTERVAL_NS: u64 = 1_000_000;

        // A process cannot hold more descriptors than the table allows, so a
        // larger set is always a malformed request rather than a huge wait.
        let count = usize::try_from(count).map_err(|_| Errno::Invalid)?;

        if count > proc::MAX_FILES {
            return Err(Errno::Invalid);
        }

        let byte_len = count
            .checked_mul(POLL_FD_SIZE)
            .ok_or(Errno::Invalid)?;
        let process = current_process()?;
        let mut bytes = zeroed_bytes(byte_len)?;

        if byte_len != 0 {
            process
                .address_space()
                .read_user(VirtAddr::new(poll_fds), &mut bytes)
                .map_err(map_memory_error)?;
        }

        let (records, remainder) = bytes.as_chunks::<POLL_FD_SIZE>();
        debug_assert!(remainder.is_empty());
        let mut entries = Vec::new();
        entries
            .try_reserve_exact(records.len())
            .map_err(|_| Errno::OutOfMemory)?;
        entries.extend(records.iter().map(|record| UserPollFd {
                fd: i32::from_ne_bytes(record[..4].try_into().expect("poll fd width")),
                events: i16::from_ne_bytes(
                    record[4..6].try_into().expect("poll events width"),
                ),
                revents: 0,
            }));
        let deadline = (timeout_ms >= 0).then(|| {
            clock::monotonic_ns().saturating_add((timeout_ms as u64).saturating_mul(1_000_000))
        });

        let mut fds = Vec::new();
        fds.try_reserve_exact(entries.len())
            .map_err(|_| Errno::OutOfMemory)?;
        fds.extend(entries.iter().map(|entry| entry.fd));

        loop {
            let mut ready = 0usize;
            let descriptors = process.descriptors(&fds);

            // Arm signal interruption before sleeping so a blocked poll can be
            // aborted by a signal instead of waiting forever.
            let mut wait_events = Vec::new();
            wait_events
                .try_reserve(entries.len().saturating_add(1))
                .map_err(|_| Errno::OutOfMemory)?;
            wait_events.push(process.interrupt_event().into());
            let mut event_driven = true;

            for (entry, descriptor) in entries.iter().zip(&descriptors) {
                if entry.fd < 0 {
                    continue;
                }

                let Some(descriptor) = descriptor else {
                    continue;
                };

                let requested = PollEvents::from_bits_retain(entry.events as u16)
                    | PollEvents::ERR
                    | PollEvents::HUP;
                event_driven &= descriptor.poll_events(requested, &mut wait_events);
            }
            wait_events.sort_unstable_by_key(|event| &**event as *const Event as usize);
            wait_events.dedup_by_key(|event| &**event as *const Event as usize);
            let listeners = wait_events.iter().map(|event| event.listen()).collect::<Vec<_>>();

            for (entry, descriptor) in entries.iter_mut().zip(&descriptors) {
                entry.revents = 0;

                if entry.fd < 0 {
                    continue;
                }

                let requested = PollEvents::from_bits_retain(entry.events as u16);
                let events = match descriptor {
                    Some(descriptor) => descriptor.poll(requested),
                    None => PollEvents::NVAL,
                };
                entry.revents = events.bits() as i16;

                if !events.is_empty() {
                    ready += 1;
                }
            }

            let now = clock::monotonic_ns();

            if ready != 0 || timeout_ms == 0 || deadline.is_some_and(|value| now >= value) {
                let (records, remainder) = bytes.as_chunks_mut::<POLL_FD_SIZE>();
                debug_assert!(remainder.is_empty());

                for (entry, record) in entries.iter().zip(records) {
                    record[..4].copy_from_slice(&entry.fd.to_ne_bytes());
                    record[4..6].copy_from_slice(&entry.events.to_ne_bytes());
                    record[6..8].copy_from_slice(&entry.revents.to_ne_bytes());
                }

                if byte_len != 0 {
                    process
                        .address_space()
                        .write_user(VirtAddr::new(poll_fds), &bytes)
                        .map_err(map_memory_error)?;
                }

                return Ok(ready as u64);
            }

            if process.prepare_interrupt_wait() {
                return Err(Errno::Interrupted);
            }

            if event_driven {
                if let Some(deadline) = deadline {
                    let remaining = deadline.saturating_sub(now).max(1);
                    let _ = clock::wait_listeners_timeout(
                        &listeners,
                        Duration::from_nanos(remaining),
                    );
                } else {
                    EventListener::wait_any(&listeners);
                }
            } else {
                let sleep_ns = deadline
                    .map(|value| value.saturating_sub(now).min(POLL_INTERVAL_NS))
                    .unwrap_or(POLL_INTERVAL_NS);
                clock::sleep(Duration::from_nanos(sleep_ns));
            }
        }
    }
}

/// Resolves the pathname, opens an object, and installs a descriptor for it.
fn file_open_at(process: &Process, dirfd: i32, path: u64, flags: u64, mode: u64) -> Result<u64> {
    let AtPath::Vfs { base, path } = resolve_at_path(process, dirfd, path, EmptyPath::Reject)?
    else {
        unreachable!("non-empty paths cannot resolve to pipes");
    };

    let open_flags = parse_open_flags(flags)?;
    let mode = process.apply_umask(mode as u16);

    let file = fs::open_at(&process.credentials(), &base, &path, open_flags, mode)
        .map_err(map_fs_error)?;
    let fd = process
        .install_file(file.clone(), flags & O_CLOEXEC != 0)
        .map_err(map_process_error)?;
    if flags & O_NOCTTY == 0
        && process.session() == process.pid()
        && !process.has_controlling_tty()
        && file
            .ioctl(
                ioctl_context(process)?,
                crate::device::tty::TIOCSCTTY,
                0,
                &mut [],
            )
            .is_ok()
    {
        process.set_controlling_tty(file);
    }

    Ok(fd as u64)
}

/// Checks requested access with the real or effective credentials selected by the caller.
fn file_access_at(process: &Process, dirfd: i32, path: u64, mode: u64, flags: u64) -> Result<u64> {
    if mode & !0o7 != 0 || flags & !(AT_EACCESS | AT_SYMLINK_NOFOLLOW | AT_EMPTY_PATH) != 0 {
        return Err(Errno::Invalid);
    }

    let empty = if flags & AT_EMPTY_PATH != 0 {
        EmptyPath::AllowAny
    } else {
        EmptyPath::Reject
    };

    let mut credentials = process.credentials();

    if flags & AT_EACCESS == 0 {
        credentials.use_real_ids();
    }

    let (permissions, kind) = match resolve_at_path(process, dirfd, path, empty)? {
        AtPath::Vfs { base, path } => {
            let anchor = if path.is_empty() {
                base
            } else {
                fs::resolve_at(&credentials, &base, &path, flags & AT_SYMLINK_NOFOLLOW == 0)
                    .map_err(map_fs_error)?
            };

            fs::vfs::check_access(&credentials, anchor.vnode(), mode as u16)
                .map_err(map_fs_error)?;

            if mode & u64::from(fs::vfs::WRITE) != 0
                && anchor.filesystem().read_only()
                && matches!(
                    anchor.vnode().kind(),
                    VnodeKind::Directory | VnodeKind::Regular | VnodeKind::Symlink
                )
            {
                return Err(Errno::ReadOnly);
            }

            return Ok(0);
        }
        AtPath::Pipe => (0o666, VnodeKind::Fifo),
        AtPath::Anonymous => (0o600, VnodeKind::Regular),
        AtPath::Socket(_) => (0o777, VnodeKind::Socket),
    };

    if !fs::vfs::mode_allows(&credentials, 0, 0, permissions, kind, mode as u16) {
        return Err(Errno::Access);
    }

    Ok(0)
}

/// Resolves a vnode or descriptor and encodes the requested stat ABI revision.
fn file_stat_at(process: &Process, dirfd: i32, path: u64, flags: u64, output: u64) -> Result<u64> {
    const EXTENDED: u64 = 1 << 31;
    const OWNERSHIP: u64 = 1 << 30;
    let length = if flags & OWNERSHIP != 0 {
        80
    } else if flags & EXTENDED != 0 {
        72
    } else {
        64
    };

    if flags & !(AT_SYMLINK_NOFOLLOW | AT_NO_AUTOMOUNT | AT_EMPTY_PATH | EXTENDED | OWNERSHIP) != 0
    {
        return Err(Errno::Invalid);
    }

    let empty = if flags & AT_EMPTY_PATH != 0 {
        EmptyPath::AllowAny
    } else {
        EmptyPath::Reject
    };

    match resolve_at_path(process, dirfd, path, empty)? {
        AtPath::Vfs { base, path } => {
            let vnode = lookup_at(
                &process.credentials(),
                &base,
                &path,
                flags & AT_SYMLINK_NOFOLLOW == 0,
            )?;
            write_user_stat(
                process,
                output,
                vnode.getattr().map_err(map_fs_error)?,
                length,
            )
        }
        AtPath::Pipe => {
            write_user_stat_record(process, output, UserStat::anonymous(0o666, 6), length)
        }
        AtPath::Anonymous => {
            write_user_stat_record(process, output, UserStat::anonymous(0o600, 1), length)
        }
        AtPath::Socket(id) => {
            let mut stat = UserStat::anonymous(0o777, 7);
            stat.inode = id as u64;
            write_user_stat_record(process, output, stat, length)
        }
    }
}

/// Copies the symlink target without interpreting it or appending a NUL byte.
fn file_readlink_at(
    process: &Process,
    dirfd: i32,
    path: u64,
    buffer: u64,
    size: u64,
) -> Result<u64> {
    let size = clamped_io_size(size);

    if size == 0 {
        return Err(Errno::Invalid);
    }

    let AtPath::Vfs { base, path } = resolve_at_path(process, dirfd, path, EmptyPath::AllowVfs)?
    else {
        unreachable!("pipe paths are rejected by the resolver");
    };

    let target = lookup_at(&process.credentials(), &base, &path, false)?
        .readlink()
        .map_err(map_fs_error)?;
    let length = target.len().min(size);
    process
        .address_space()
        .write_user(VirtAddr::new(buffer), &target[..length])
        .map_err(map_memory_error)?;
    Ok(length as u64)
}

/// Removes a pathname or an empty directory according to the flags.
fn file_unlink_at(process: &Process, dirfd: i32, path: u64, flags: u64) -> Result<u64> {
    if flags & !AT_REMOVEDIR != 0 {
        return Err(Errno::Invalid);
    }

    let AtPath::Vfs { base, path } = resolve_at_path(process, dirfd, path, EmptyPath::Reject)?
    else {
        unreachable!("non-empty paths cannot resolve to pipes");
    };
    fs::unlink_at(
        &process.credentials(),
        &base,
        &path,
        flags & AT_REMOVEDIR != 0,
    )
    .map_err(map_fs_error)?;

    Ok(0)
}

/// Creates a directory using the caller's mode mask.
fn file_mkdir_at(process: &Process, dirfd: i32, path: u64, mode: u64) -> Result<u64> {
    let AtPath::Vfs { base, path } = resolve_at_path(process, dirfd, path, EmptyPath::Reject)?
    else {
        unreachable!("non-empty paths cannot resolve to pipes");
    };
    fs::create_dir_at(
        &process.credentials(),
        &base,
        &path,
        process.apply_umask(mode as u16),
    )
    .map_err(map_fs_error)?;

    Ok(0)
}

/// Resolves a path or descriptor and validates the requested mode change.
fn file_chmod_at(process: &Process, dirfd: i32, path: u64, mode: u64, flags: u64) -> Result<u64> {
    if flags & !(AT_SYMLINK_NOFOLLOW | AT_EMPTY_PATH) != 0 {
        return Err(Errno::Invalid);
    }

    // A null path with no flags is the native descriptor-only fchmod request.
    if path == 0 && flags == 0 {
        let Some(Descriptor::File(file)) = process.descriptor(dirfd) else {
            return Err(Errno::BadFileDescriptor);
        };

        if file.is_path() {
            return Err(Errno::BadFileDescriptor);
        }

        change_mode(file.vnode(), &process.credentials(), mode as u16)?;
        return Ok(0);
    }

    let empty = if flags & AT_EMPTY_PATH != 0 {
        EmptyPath::AllowVfs
    } else {
        EmptyPath::Reject
    };

    let AtPath::Vfs { base, path } = resolve_at_path(process, dirfd, path, empty)? else {
        unreachable!("pipe paths are rejected by the resolver");
    };

    let credentials = process.credentials();
    let vnode = lookup_at(&credentials, &base, &path, flags & AT_SYMLINK_NOFOLLOW == 0)?;

    if flags & AT_SYMLINK_NOFOLLOW != 0 && vnode.kind() == VnodeKind::Symlink {
        return Err(Errno::NotSupported);
    }
    change_mode(&vnode, &credentials, mode as u16)?;

    Ok(0)
}

/// Checks owner permissions under the topology gate and applies mode bits.
fn change_mode(vnode: &Vnode, credentials: &Credentials, mut mode: u16) -> Result<()> {
    let _mutation = fs::namespace::topology();
    let attrs = vnode.getattr().map_err(map_fs_error)?;

    if !credentials.is_root() {
        if credentials.users.effective != attrs.uid {
            return Err(Errno::Permission);
        }

        if !credentials.in_group(attrs.gid) {
            mode &= !0o2000;
        }
    }
    vnode
        .setattr(fs::SetAttr {
            mode: Some(mode & 0o7777),
            ..Default::default()
        })
        .map_err(map_fs_error)
}

/// Checks permission to change ownership and clears regular-file set-ID bits when required.
fn change_owner(vnode: &Vnode, credentials: &Credentials, uid: u32, gid: u32) -> Result<()> {
    let _mutation = fs::namespace::topology();
    let attrs = vnode.getattr().map_err(map_fs_error)?;
    let uid = (uid != INVALID_ID).then_some(uid);
    let gid = (gid != INVALID_ID).then_some(gid);

    if !credentials.is_root()
        && (credentials.users.effective != attrs.uid
            || uid.is_some_and(|id| id != attrs.uid)
            || gid.is_some_and(|id| id != attrs.gid && !credentials.in_group(id)))
    {
        return Err(Errno::Permission);
    }

    let mode = (attrs.kind == VnodeKind::Regular && (uid.is_some() || gid.is_some()))
        .then_some(attrs.mode & !0o6000);
    vnode
        .setattr(fs::SetAttr {
            uid,
            gid,
            mode,
            ..Default::default()
        })
        .map_err(map_fs_error)
}

crate::syscall_handler! {
    /// Changes ownership through a directory-relative path or descriptor.
    syscall_file_fchownat(_frame, dirfd: i32 = 0, path: u64 = 1, uid: u32 = 2, gid: u32 = 3, flags: u64 = 4) {
        if flags & !(AT_SYMLINK_NOFOLLOW | AT_EMPTY_PATH) != 0 {
            return Err(Errno::Invalid);
        }

        let process = current_process()?;
        let credentials = process.credentials();
        let empty = if flags & AT_EMPTY_PATH != 0 {
            EmptyPath::AllowVfs
        } else {
            EmptyPath::Reject
        };

        let AtPath::Vfs { base, path } = resolve_at_path(&process, dirfd, path, empty)? else {
            unreachable!("ownership changes require a vnode");
        };

        let vnode = lookup_at(&credentials, &base, &path, flags & AT_SYMLINK_NOFOLLOW == 0)?;
        change_owner(&vnode, &credentials, uid, gid)?;

        Ok(0)
    }
}

/// Resolves a pathname or file descriptor and applies the requested timestamps.
fn file_utimens_at(
    process: &Process,
    dirfd: i32,
    path: u64,
    times: u64,
    flags: u64,
) -> Result<u64> {
    if flags & !(AT_SYMLINK_NOFOLLOW | AT_EMPTY_PATH) != 0
        || (path == 0 && flags & AT_SYMLINK_NOFOLLOW != 0)
    {
        return Err(Errno::Invalid);
    }

    let now = FileTimes::now();
    let (accessed_ns, modified_ns, both_now) = if times == 0 {
        (Some(now), Some(now), true)
    } else {
        let mut bytes = [0; 32];
        process
            .address_space()
            .read_user(VirtAddr::new(times), &mut bytes)
            .map_err(map_memory_error)?;
        let [accessed, modified] = bytes.as_chunks::<16>().0 else {
            unreachable!("utimensat reads exactly two timespecs");
        };
        (
            decode_timestamp(accessed, now)?,
            decode_timestamp(modified, now)?,
            [accessed, modified]
                .into_iter()
                .all(|ts| i64::from_ne_bytes(ts[8..].try_into().unwrap()) == UTIME_NOW),
        )
    };

    if accessed_ns.is_none() && modified_ns.is_none() {
        return Ok(0);
    }

    let credentials = process.credentials();
    let vnode = if path == 0 {
        let Some(Descriptor::File(file)) = process.descriptor(dirfd) else {
            return Err(Errno::BadFileDescriptor);
        };
        file.vnode().clone()
    } else {
        let empty = if flags & AT_EMPTY_PATH != 0 {
            EmptyPath::AllowVfs
        } else {
            EmptyPath::Reject
        };

        let AtPath::Vfs { base, path } = resolve_at_path(process, dirfd, path, empty)? else {
            unreachable!("timestamp updates require a vnode");
        };
        lookup_at(&credentials, &base, &path, flags & AT_SYMLINK_NOFOLLOW == 0)?
    };

    let _mutation = fs::namespace::topology();
    let attrs = vnode.getattr().map_err(map_fs_error)?;

    if !credentials.is_root() && credentials.users.effective != attrs.uid {
        if !both_now {
            return Err(Errno::Permission);
        }
        fs::vfs::check_mode(&credentials, attrs, fs::vfs::WRITE).map_err(map_fs_error)?;
    }
    vnode
        .setattr(fs::SetAttr {
            accessed_ns,
            modified_ns,
            ..Default::default()
        })
        .map_err(map_fs_error)?;
    Ok(0)
}

/// Decodes one signed ABI timespec and handles the two special nanosecond values.
fn decode_timestamp(bytes: &[u8; 16], now: i64) -> Result<Option<i64>> {
    let (seconds, nanos) = bytes.split_at(8);
    let nanos = i64::from_ne_bytes(nanos.try_into().unwrap());

    match nanos {
        UTIME_NOW => Ok(Some(now)),
        UTIME_OMIT => Ok(None),
        0..NSEC_PER_SEC => {
            let seconds = i64::from_ne_bytes(seconds.try_into().unwrap());
            let value = i128::from(seconds) * i128::from(NSEC_PER_SEC) + i128::from(nanos);
            i64::try_from(value).map(Some).map_err(|_| Errno::Overflow)
        }
        _ => Err(Errno::Invalid),
    }
}

/// Resolves the two directory anchors and submits an atomic namespace rename.
fn file_rename_at(
    process: &Process,
    source_dirfd: i32,
    source: u64,
    target_dirfd: i32,
    target: u64,
) -> Result<u64> {
    let AtPath::Vfs {
        base: source_base,
        path: source,
    } = resolve_at_path(process, source_dirfd, source, EmptyPath::Reject)?
    else {
        unreachable!("non-empty paths cannot resolve to pipes");
    };

    let AtPath::Vfs {
        base: target_base,
        path: target,
    } = resolve_at_path(process, target_dirfd, target, EmptyPath::Reject)?
    else {
        unreachable!("non-empty paths cannot resolve to pipes");
    };
    fs::rename_at(
        &process.credentials(),
        &source_base,
        &source,
        &target_base,
        &target,
    )
    .map_err(map_fs_error)?;

    Ok(0)
}

/// Resolves the two directory anchors and applies the source follow policy.
fn file_link_at(
    process: &Process,
    source_dirfd: i32,
    source: u64,
    target_dirfd: i32,
    target: u64,
    flags: u64,
) -> Result<u64> {
    if flags & !(AT_SYMLINK_FOLLOW | AT_EMPTY_PATH) != 0 {
        return Err(Errno::Invalid);
    }

    let source_empty = if flags & AT_EMPTY_PATH != 0 {
        EmptyPath::AllowVfs
    } else {
        EmptyPath::Reject
    };

    let AtPath::Vfs {
        base: source_base,
        path: source,
    } = resolve_at_path(process, source_dirfd, source, source_empty)?
    else {
        unreachable!("pipe paths are rejected by the resolver");
    };

    let AtPath::Vfs {
        base: target_base,
        path: target,
    } = resolve_at_path(process, target_dirfd, target, EmptyPath::Reject)?
    else {
        unreachable!("non-empty paths cannot resolve to pipes");
    };
    fs::link_at(
        &process.credentials(),
        &source_base,
        &source,
        flags & AT_SYMLINK_FOLLOW != 0,
        &target_base,
        &target,
    )
    .map_err(map_fs_error)?;

    Ok(0)
}

/// Reads a byte link target and creates it relative to the supplied anchor.
fn file_symlink_at(process: &Process, target: u64, dirfd: i32, path: u64) -> Result<u64> {
    let target = read_user_path(process, target)?;
    let AtPath::Vfs { base, path } = resolve_at_path(process, dirfd, path, EmptyPath::Reject)?
    else {
        unreachable!("non-empty paths cannot resolve to pipes");
    };
    fs::symlink_at(&process.credentials(), &target, &base, &path).map_err(map_fs_error)?;

    Ok(0)
}

/// Reads a userspace path and selects its root, working directory, or descriptor anchor.
fn resolve_at_path(
    process: &Process,
    dirfd: i32,
    address: u64,
    empty: EmptyPath,
) -> Result<AtPath> {
    let path = read_user_path(process, address)?;

    if path.first() == Some(&b'/') {
        return Ok(AtPath::Vfs {
            base: fs::root_anchor().map_err(map_fs_error)?,
            path,
        });
    }

    if path.is_empty() && matches!(empty, EmptyPath::Reject) {
        return Err(Errno::NoEntry);
    }

    if dirfd == AT_FDCWD {
        return Ok(AtPath::Vfs {
            base: process.cwd_anchor(),
            path: if path.is_empty() { b".".to_vec() } else { path },
        });
    }

    match process.descriptor(dirfd).ok_or(Errno::BadFileDescriptor)? {
        Descriptor::File(file) => {
            if !path.is_empty() && file.vnode().kind() != VnodeKind::Directory {
                return Err(Errno::NotDirectory);
            }

            Ok(AtPath::Vfs {
                base: file.path_anchor(),
                path,
            })
        }
        Descriptor::Pipe(_) if path.is_empty() && matches!(empty, EmptyPath::AllowAny) => {
            Ok(AtPath::Pipe)
        }
        Descriptor::Pipe(_) if path.is_empty() => Err(Errno::BadFileDescriptor),
        Descriptor::Pipe(_) => Err(Errno::NotDirectory),
        Descriptor::SignalFd(_) if path.is_empty() && matches!(empty, EmptyPath::AllowAny) => {
            Ok(AtPath::Anonymous)
        }
        Descriptor::SignalFd(_) if path.is_empty() => Err(Errno::BadFileDescriptor),
        Descriptor::SignalFd(_) => Err(Errno::NotDirectory),
        Descriptor::Unix(socket) if path.is_empty() && matches!(empty, EmptyPath::AllowAny) => {
            Ok(AtPath::Socket(socket.id))
        }
        Descriptor::Epoll(_)
        | Descriptor::Unix(_)
        | Descriptor::Inotify(_)
        | Descriptor::TimerFd(_)
        | Descriptor::EventFd(_)
            if path.is_empty() && matches!(empty, EmptyPath::AllowAny) =>
        {
            Ok(AtPath::Anonymous)
        }
        Descriptor::Epoll(_)
        | Descriptor::Unix(_)
        | Descriptor::Inotify(_)
        | Descriptor::TimerFd(_)
        | Descriptor::EventFd(_)
            if path.is_empty() =>
        {
            Err(Errno::BadFileDescriptor)
        }
        Descriptor::Epoll(_)
        | Descriptor::Unix(_)
        | Descriptor::Inotify(_)
        | Descriptor::TimerFd(_)
        | Descriptor::EventFd(_) => Err(Errno::NotDirectory),
    }
}

/// Resolves a nonempty path or returns the vnode named by its descriptor.
fn lookup_at(
    credentials: &Credentials,
    base: &PathAnchor,
    path: &[u8],
    follow_final: bool,
) -> Result<Vnode> {
    // An accepted AT_EMPTY_PATH names the description itself, including an
    // O_PATH handle to a regular file or an unfollowed symbolic link.
    if path.is_empty() {
        return Ok(base.vnode().clone());
    }
    fs::resolve_at(credentials, base, path, follow_final)
        .map(|anchor| anchor.vnode().clone())
        .map_err(map_fs_error)
}

/// Validates and translates userspace access, creation, and status bits.
fn parse_open_flags(flags: u64) -> Result<OpenFlags> {
    if flags & O_PATH != 0 {
        let mut result = OpenFlags::PATH;
        result.set(OpenFlags::DIRECTORY, flags & O_DIRECTORY != 0);
        result.set(OpenFlags::NOFOLLOW, flags & O_NOFOLLOW != 0);
        return Ok(result);
    }

    let allowed = O_ACCMODE
        | O_CREAT
        | O_EXCL
        | O_NOCTTY
        | O_TRUNC
        | O_APPEND
        | O_NONBLOCK
        | O_LARGEFILE
        | O_DIRECTORY
        | O_NOFOLLOW
        | O_CLOEXEC;
    if flags & !allowed != 0 {
        return Err(Errno::Invalid);
    }

    let mut open_flags = match flags & O_ACCMODE {
        0 => OpenFlags::READ,
        O_WRONLY => OpenFlags::WRITE,
        O_RDWR => OpenFlags::READ | OpenFlags::WRITE,
        _ => return Err(Errno::Invalid),
    };
    open_flags.set(OpenFlags::CREATE, flags & O_CREAT != 0);
    open_flags.set(OpenFlags::EXCLUSIVE, flags & O_EXCL != 0);
    open_flags.set(OpenFlags::TRUNCATE, flags & O_TRUNC != 0);
    open_flags.set(OpenFlags::APPEND, flags & O_APPEND != 0);
    open_flags.set(OpenFlags::DIRECTORY, flags & O_DIRECTORY != 0);
    open_flags.set(OpenFlags::NOFOLLOW, flags & O_NOFOLLOW != 0);
    open_flags.set(OpenFlags::NONBLOCK, flags & O_NONBLOCK != 0);
    open_flags.set(OpenFlags::NOCTTY, flags & O_NOCTTY != 0);

    Ok(open_flags)
}

/// Snapshots the process identity and terminal session state for a device callback.
fn ioctl_context(process: &Process) -> Result<IoctlContext> {
    Ok(IoctlContext {
        process_id: process.pid(),
        process_group: i32::try_from(process.process_group()).map_err(|_| Errno::Overflow)?,
        session_id: i32::try_from(process.session()).map_err(|_| Errno::Overflow)?,
        is_session_leader: process.session() == process.pid(),
    })
}

/// Converts vnode attributes and device identity to the syscall's stat record.
fn write_user_stat(
    process: &Process,
    output: u64,
    attributes: VnodeAttr,
    length: usize,
) -> Result<u64> {
    write_user_stat_record(
        process,
        output,
        UserStat {
            device: attributes.key.filesystem.get(),
            inode: attributes.key.node.get(),
            mode: u32::from(attributes.mode),
            kind: vnode_kind(attributes.kind),
            links: attributes.links,
            size: attributes.size,
            accessed_ns: attributes.accessed_ns,
            modified_ns: attributes.modified_ns,
            changed_ns: attributes.changed_ns,
            rdev: fs::devfs::device_number(attributes.key).unwrap_or(0),
            uid: attributes.uid,
            gid: attributes.gid,
        },
        length,
    )
}

/// Encodes the native stat fields and copies the ABI revision requested by the
/// caller. A fault during a multi-page copy may leave a partial user record.
fn write_user_stat_record(
    process: &Process,
    output: u64,
    stat: UserStat,
    length: usize,
) -> Result<u64> {
    let mut bytes = [0u8; 80];
    bytes[72..76].copy_from_slice(&stat.uid.to_ne_bytes());
    bytes[76..80].copy_from_slice(&stat.gid.to_ne_bytes());
    bytes[64..72].copy_from_slice(&stat.rdev.to_ne_bytes());
    bytes[0..8].copy_from_slice(&stat.device.to_ne_bytes());
    bytes[8..16].copy_from_slice(&stat.inode.to_ne_bytes());
    bytes[16..20].copy_from_slice(&stat.mode.to_ne_bytes());
    bytes[20..24].copy_from_slice(&stat.kind.to_ne_bytes());
    bytes[24..32].copy_from_slice(&stat.links.to_ne_bytes());
    bytes[32..40].copy_from_slice(&stat.size.to_ne_bytes());
    bytes[40..48].copy_from_slice(&stat.accessed_ns.to_ne_bytes());
    bytes[48..56].copy_from_slice(&stat.modified_ns.to_ne_bytes());
    bytes[56..64].copy_from_slice(&stat.changed_ns.to_ne_bytes());
    process
        .address_space()
        .write_user(VirtAddr::new(output), &bytes[..length])
        .map_err(map_memory_error)?;
    Ok(0)
}

/// Encodes a vnode type for the native stat ABI.
fn vnode_kind(kind: VnodeKind) -> u32 {
    match kind {
        VnodeKind::Regular => 1,
        VnodeKind::Directory => 2,
        VnodeKind::Symlink => 3,
        VnodeKind::CharacterDevice => 4,
        VnodeKind::BlockDevice => 5,
        VnodeKind::Fifo => 6,
        VnodeKind::Socket => 7,
    }
}

/// Encodes a vnode type using the directory-entry ABI values.
fn dirent_kind(kind: VnodeKind) -> u8 {
    match kind {
        VnodeKind::Regular => 8,
        VnodeKind::Directory => 4,
        VnodeKind::Symlink => 10,
        VnodeKind::CharacterDevice => 2,
        VnodeKind::BlockDevice => 6,
        VnodeKind::Fifo => 1,
        VnodeKind::Socket => 12,
    }
}

/// Open-status flags shared by fcntl and procfs descriptor metadata.
pub(super) fn descriptor_open_flags(descriptor: &Descriptor, close_on_exec: bool) -> u64 {
    let descriptor_flags = if close_on_exec { O_CLOEXEC } else { 0 };
    let (access, nonblocking) = match descriptor {
        Descriptor::File(file) => {
            return open_flags_to_user(file.flags()) | descriptor_flags;
        }
        Descriptor::Unix(socket) => (O_RDWR, socket.is_nonblocking()),
        Descriptor::Pipe(pipe) => (pipe.access_mode(), pipe.is_nonblocking()),
        Descriptor::SignalFd(fd) => (0, fd.is_nonblocking()),
        Descriptor::Epoll(_) => (0, false),
        Descriptor::Inotify(fd) => (0, fd.is_nonblocking()),
        Descriptor::TimerFd(fd) => (0, fd.is_nonblocking()),
        Descriptor::EventFd(fd) => (O_RDWR, fd.is_nonblocking()),
    };

    let status_flags = if nonblocking { O_NONBLOCK } else { 0 };

    access | status_flags | descriptor_flags
}

/// Converts shared description flags to the values consumed by fcntl and procfs.
fn open_flags_to_user(flags: OpenFlags) -> u64 {
    if flags.contains(OpenFlags::PATH) {
        return O_PATH
            | if flags.contains(OpenFlags::DIRECTORY) {
                O_DIRECTORY
            } else {
                0
            }
            | if flags.contains(OpenFlags::NOFOLLOW) {
                O_NOFOLLOW
            } else {
                0
            };
    }

    let mut result = match (
        flags.contains(OpenFlags::READ),
        flags.contains(OpenFlags::WRITE),
    ) {
        (true, true) => O_RDWR,
        (false, true) => O_WRONLY,
        _ => 0,
    };

    if flags.contains(OpenFlags::APPEND) {
        result |= O_APPEND;
    }

    if flags.contains(OpenFlags::NONBLOCK) {
        result |= O_NONBLOCK;
    }
    result
}

/// Checks access for a zero-length transfer without touching a buffer or device.
fn validate_empty_io(descriptor: &Descriptor, writing: bool) -> Result<()> {
    let permitted = match descriptor {
        Descriptor::File(file) => {
            let required = if writing {
                OpenFlags::WRITE
            } else {
                OpenFlags::READ
            };

            if !file.flags().contains(required) {
                return Err(Errno::BadFileDescriptor);
            }

            if file.vnode().kind() == VnodeKind::Directory {
                return Err(Errno::IsDirectory);
            }
            true
        }
        Descriptor::Pipe(pipe) => pipe.access_mode() != if writing { 0 } else { O_WRONLY },
        Descriptor::Unix(_) | Descriptor::EventFd(_) => true,
        Descriptor::SignalFd(_) | Descriptor::Inotify(_) | Descriptor::TimerFd(_) => !writing,
        Descriptor::Epoll(_) => false,
    };

    if permitted {
        Ok(())
    } else {
        Err(Errno::BadFileDescriptor)
    }
}

/// Dispatches a read to the backend represented by the descriptor.
fn descriptor_read(descriptor: &Descriptor, sink: &mut IoSink<'_>) -> Result<usize> {
    match descriptor {
        Descriptor::File(file) => file.read(sink).map_err(map_fs_error),
        Descriptor::Unix(socket) => socket.read(sink),
        Descriptor::Pipe(pipe) => pipe.read(sink).map_err(map_pipe_error),
        Descriptor::SignalFd(signal_fd) => signal_fd.read(sink),
        Descriptor::Epoll(_) => Err(Errno::BadFileDescriptor),
        Descriptor::Inotify(inotify) => inotify.read(sink),
        Descriptor::TimerFd(timer) => timer.read(sink),
        Descriptor::EventFd(counter) => counter.read(sink),
    }
}

/// Dispatches a write to a backend that accepts byte input.
fn descriptor_write(descriptor: &Descriptor, source: &IoSource<'_>) -> Result<usize> {
    match descriptor {
        Descriptor::File(file) => file.write(source).map_err(map_fs_error),
        Descriptor::Unix(socket) => socket.write(source),
        Descriptor::Pipe(pipe) => pipe.write(source).map_err(map_pipe_error),
        Descriptor::EventFd(counter) => counter.write(source),
        Descriptor::SignalFd(_)
        | Descriptor::Epoll(_)
        | Descriptor::Inotify(_)
        | Descriptor::TimerFd(_) => Err(Errno::BadFileDescriptor),
    }
}

/// Sends the applicable stop signal before a background controlling-terminal transfer.
fn check_terminal_job_control(
    process: &Process,
    descriptor: &Descriptor,
    writing: bool,
) -> Result<()> {
    let Descriptor::File(file) = descriptor else {
        return Ok(());
    };

    if process.controlling_tty_key() != Some(file.vnode().key()) {
        return Ok(());
    }

    let Some(terminal) = file.terminal_state() else {
        return Ok(());
    };

    if terminal.session <= 0
        || terminal.session as usize != process.session()
        || terminal.foreground_group <= 0
        || terminal.foreground_group as usize == process.process_group()
        || writing && !terminal.stop_background_output
    {
        return Ok(());
    }

    let signal = if writing {
        proc::signal::SIGTTOU
    } else {
        proc::signal::SIGTTIN
    };
    proc::signal::send_kernel_process_group(process.process_group(), signal);

    Err(Errno::Interrupted)
}

/// Clamps a user-supplied transfer length to the per-call maximum.
///
/// POSIX allows a short transfer, so an oversized request is truncated rather
/// than rejected.
fn clamped_io_size(size: u64) -> usize {
    size.min(MAX_IO_SIZE as u64) as usize
}

/// Validates the buffer length for transfers whose record layout cannot be shortened.
fn checked_io_size(size: u64) -> Result<usize> {
    let size = usize::try_from(size).map_err(|_| Errno::Overflow)?;

    if size > MAX_IO_SIZE {
        return Err(Errno::Invalid);
    }

    Ok(size)
}

/// Allocates a zero-filled syscall staging buffer with fallible allocation.
fn zeroed_bytes(length: usize) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    bytes
        .try_reserve_exact(length)
        .map_err(|_| Errno::OutOfMemory)?;
    bytes.resize(length, 0);

    Ok(bytes)
}

/// Preserves pipe-specific failures at the syscall boundary.
fn map_pipe_error(error: PipeError) -> Errno {
    match error {
        PipeError::NoReader => Errno::NoDeviceAddress,
        PipeError::BadDescriptor => Errno::BadFileDescriptor,
        PipeError::TryAgain => Errno::TryAgain,
        PipeError::Fault => Errno::Fault,
        PipeError::Interrupted => Errno::Interrupted,
        PipeError::BrokenPipe => {
            if let Some(process) = proc::current() {
                proc::signal::send_kernel(&process, proc::signal::SIGPIPE);
            }
            Errno::BrokenPipe
        }
    }
}

crate::syscall_handler! {
    /// Creates a FIFO with the caller's requested mode and creation mask.
    syscall_file_mknodat(_frame, dirfd: i32 = 0, path: u64 = 1, mode: u64 = 2, device: u64 = 3) {
        if mode & !0o177777 != 0 || mode & 0o170000 != 0o010000 || device != 0 {
            return Err(Errno::NotSupported);
        }

        let process = current_process()?;
        let AtPath::Vfs { base, path } =
            resolve_at_path(&process, dirfd, path, EmptyPath::Reject)?
        else {
            return Err(Errno::NotDirectory);
        };

        let mode = mode as u16 & 0o7777 & !process.umask();
        fs::vfs::create_fifo_at(&process.credentials(), &base, &path, mode).map_err(map_fs_error)?;

        Ok(0)
    }
}
