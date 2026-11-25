//! Userspace module control. The syscall accepts a file descriptor for load,
//! a UTF-8 name for unload, and a resizable buffer for status.

use crate::{
    fs::{OpenFlags, VnodeKind},
    mem::VirtAddr,
    proc::Descriptor,
    syscall::{Errno, Result, current_process, map_fs_error, map_memory_error},
};

use super::{Error, abi::loader, module};

/// Operation that sizes or copies a snapshot of resident module names.
const LIST: u64 = 0;

/// Operation that loads an image from a readable file descriptor.
const LOAD: u64 = 1;

/// Operation that unloads a module by its UTF-8 name.
const UNLOAD: u64 = 2;

// Dispatches the three module-control operations from the syscall table.
crate::syscall_handler! {
    syscall_module_control(_frame, operation: u64 = 0, argument: u64 = 1, size: u64 = 2) {
        if !current_process()?.credentials().is_root() {
            return Err(Errno::Permission);
        }
        match operation {
            LIST => list(argument, size),
            LOAD if size == 0 => load(argument),
            UNLOAD => unload(argument, size),
            _ => Err(Errno::Invalid),
        }
    }
}

/// Returns the byte count of the sorted, newline-delimited snapshot. A
/// zero-length or undersized buffer is left untouched, allowing callers to
/// size a new buffer and retry if the registry grows between calls.
fn list(address: u64, size: u64) -> Result<u64> {
    let names = module::names().map_err(module_errno)?;
    let required = names.len() as u64;

    if required != 0 && size >= required {
        current_process()?
            .address_space()
            .write_user(VirtAddr::new(address), &names)
            .map_err(map_memory_error)?;
    }

    Ok(required)
}

/// Verifies the caller's descriptor and loads its regular file without changing the file offset.
fn load(argument: u64) -> Result<u64> {
    let fd = i32::try_from(argument).map_err(|_| Errno::BadFileDescriptor)?;
    let Some(Descriptor::File(file)) = current_process()?.descriptor(fd) else {
        return Err(Errno::BadFileDescriptor);
    };

    if file.is_path() || !file.flags().contains(OpenFlags::READ) {
        return Err(Errno::BadFileDescriptor);
    }
    if file.vnode().kind() != VnodeKind::Regular {
        return Err(Errno::Invalid);
    }

    loader::load_open_file(&file).map_err(|error| match error {
        Error::InvalidArgument => Errno::ExecFormat,
        error => module_errno(error),
    })?;

    Ok(0)
}

/// Copies a bounded name from userspace and requests teardown of that resident module.
fn unload(address: u64, size: u64) -> Result<u64> {
    let mut name = [0; module::MAX_NAME_BYTES];
    let size = usize::try_from(size).map_err(|_| Errno::NameTooLong)?;
    if size == 0 {
        return Err(Errno::Invalid);
    }

    let name = name.get_mut(..size).ok_or(Errno::NameTooLong)?;
    current_process()?
        .address_space()
        .read_user(VirtAddr::new(address), name)
        .map_err(map_memory_error)?;

    let name = core::str::from_utf8(name).map_err(|_| Errno::Invalid)?;
    let module = module::find(name).map_err(module_errno)?;
    module::unload(&module).map_err(module_errno)?;
    Ok(0)
}

/// Translates framework failures into syscall error numbers.
fn module_errno(error: Error) -> Errno {
    match error {
        Error::PermissionDenied => Errno::Permission,
        Error::Deferred => Errno::TryAgain,
        Error::TimedOut => Errno::TimedOut,
        error => map_fs_error(error.into()),
    }
}
