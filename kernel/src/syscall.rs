//! Shared userspace syscall ABI helpers.

use alloc::{sync::Arc, vec::Vec};
use core::{mem::size_of, time::Duration};

use crate::{
    fs,
    mem::{self, PAGE_SIZE, VirtAddr},
    proc::{self, Process},
};

const MAX_EXEC_ITEMS: usize = 256;
const MAX_EXEC_BYTES: usize = 64 * 1024;

#[repr(i64)]
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub(crate) enum Errno {
    Permission = 1,
    NoEntry = 2,
    NoProcess = 3,
    Interrupted = 4,
    Io = 5,
    NoDeviceAddress = 6,
    ExecFormat = 8,
    BadFileDescriptor = 9,
    NoChild = 10,
    TryAgain = 11,
    OutOfMemory = 12,
    Access = 13,
    Fault = 14,
    Busy = 16,
    Exists = 17,
    CrossDevice = 18,
    NotDirectory = 20,
    IsDirectory = 21,
    Invalid = 22,
    TooManyFiles = 24,
    NotTty = 25,
    TextBusy = 26,
    FileTooLarge = 27,
    NoSpace = 28,
    IllegalSeek = 29,
    ReadOnly = 30,
    BrokenPipe = 32,
    Range = 34,
    Deadlock = 35,
    NameTooLong = 36,
    NotImplemented = 38,
    NotEmpty = 39,
    Loop = 40,
    Overflow = 75,
    NotSocket = 88,
    DestinationRequired = 89,
    MessageSize = 90,
    ProtocolType = 91,
    ProtocolNotSupported = 93,
    NotSupported = 95,
    AddressInUse = 98,
    NoBuffers = 105,
    AlreadyConnected = 106,
    AlreadyInProgress = 114,
    NotConnected = 107,
    TimedOut = 110,
    ConnectionRefused = 111,
    Canceled = 125,
}

pub(crate) type Result<T> = core::result::Result<T, Errno>;

/// Defines an assembly-table-compatible syscall handler.
///
/// Arguments name their source slot in the six-register userspace ABI. The
/// handler body returns [`crate::syscall::Result<u64>`].
#[macro_export]
macro_rules! syscall_handler {
    (
        $name:ident(
            $frame:ident
            $(, $argument:ident : $argument_type:ty = $argument_index:literal)*
            $(,)?
        ) -> raw
        $body:block
    ) => {
        #[unsafe(no_mangle)]
        pub(crate) extern "C" fn $name(
            $frame: &mut $crate::arch::cpu::TrapFrame,
        ) -> i64 {
            $(
                let $argument =
                    $frame.syscall_argument($argument_index) as $argument_type;
            )*
            $body
        }
    };
    (
        $name:ident(
            $frame:ident
            $(, $argument:ident : $argument_type:ty = $argument_index:literal)*
            $(,)?
        ) -> !
        $body:block
    ) => {
        #[unsafe(no_mangle)]
        pub(crate) extern "C" fn $name(
            $frame: &mut $crate::arch::cpu::TrapFrame,
        ) -> i64 {
            $(
                let $argument =
                    $frame.syscall_argument($argument_index) as $argument_type;
            )*
            $body
        }
    };
    (
        $(#[$attribute:meta])*
        $name:ident(
            $frame:ident
            $(, $argument:ident : $argument_type:ty = $argument_index:literal)*
            $(,)?
        )
        $body:block
    ) => {
        $(#[$attribute])*
        #[unsafe(no_mangle)]
        pub(crate) extern "C" fn $name(
            $frame: &mut $crate::arch::cpu::TrapFrame,
        ) -> i64 {
            $(
                let $argument =
                    $frame.syscall_argument($argument_index) as $argument_type;
            )*
            #[allow(clippy::redundant_closure_call)]
            let result = (|| -> $crate::syscall::Result<u64> { $body })();
            $crate::syscall::raw_result(result)
        }
    };
}

pub(crate) fn raw_result(result: Result<u64>) -> i64 {
    match result {
        Ok(value) => value as i64,
        Err(error) => -(error as i64),
    }
}

crate::syscall_handler! {
    syscall_not_implemented(_frame) {
        Err(Errno::NotImplemented)
    }
}

pub(crate) fn current_process() -> Result<Arc<Process>> {
    proc::current().ok_or(Errno::Invalid)
}

/// Reads a NUL-terminated byte string from user memory.
///
/// The copy is page-bounded so that a string ending near a page boundary never
/// faults the following page, and chunked so that a path costs a handful of
/// address-space walks instead of one per byte.
pub(crate) fn read_user_bytes(process: &Process, address: u64, limit: usize) -> Result<Vec<u8>> {
    const CHUNK: usize = 128;

    let address_space = process.address_space();
    let mut bytes = Vec::new();
    let mut chunk = [0u8; CHUNK];
    let mut offset = 0usize;
    while offset < limit {
        let start = address.checked_add(offset as u64).ok_or(Errno::Fault)?;
        let page_remaining = (PAGE_SIZE - (start % PAGE_SIZE)) as usize;
        let count = page_remaining.min(CHUNK).min(limit - offset);
        address_space
            .read_user(VirtAddr::new(start), &mut chunk[..count])
            .map_err(map_memory_error)?;
        if let Some(index) = chunk[..count].iter().position(|byte| *byte == 0) {
            bytes.extend_from_slice(&chunk[..index]);
            return Ok(bytes);
        }
        bytes.extend_from_slice(&chunk[..count]);
        offset += count;
    }
    Err(Errno::NameTooLong)
}

/// Reads a filesystem path from user memory without imposing UTF-8 semantics.
pub(crate) fn read_user_path(process: &Process, address: u64) -> Result<Vec<u8>> {
    read_user_bytes(process, address, fs::path::MAX_PATH_LEN)
}

/// Reads a NULL-terminated array of byte strings from user memory.
pub(crate) fn read_user_path_array(process: &Process, address: u64) -> Result<Vec<Vec<u8>>> {
    if address == 0 {
        return Ok(Vec::new());
    }
    let mut strings = Vec::new();
    let mut total_bytes = 0usize;
    for index in 0..MAX_EXEC_ITEMS {
        let pointer_address = address
            .checked_add((index * size_of::<u64>()) as u64)
            .ok_or(Errno::Fault)?;
        let pointer = read_user_u64(process, pointer_address)?;
        if pointer == 0 {
            return Ok(strings);
        }
        let string = read_user_path(process, pointer)?;
        total_bytes = total_bytes
            .checked_add(string.len() + 1)
            .ok_or(Errno::Overflow)?;
        if total_bytes > MAX_EXEC_BYTES {
            return Err(Errno::Invalid);
        }
        strings.push(string);
    }
    Err(Errno::Invalid)
}

pub(crate) fn read_user_u64(process: &Process, address: u64) -> Result<u64> {
    let mut bytes = [0u8; size_of::<u64>()];
    process
        .address_space()
        .read_user(VirtAddr::new(address), &mut bytes)
        .map_err(map_memory_error)?;
    Ok(u64::from_ne_bytes(bytes))
}

pub(crate) fn read_user_i32(process: &Process, address: u64) -> Result<i32> {
    let mut bytes = [0u8; size_of::<i32>()];
    process
        .address_space()
        .read_user(VirtAddr::new(address), &mut bytes)
        .map_err(map_memory_error)?;
    Ok(i32::from_ne_bytes(bytes))
}

pub(crate) fn read_user_timespec(process: &Process, address: u64) -> Result<Duration> {
    let mut bytes = [0u8; 16];
    process
        .address_space()
        .read_user(VirtAddr::new(address), &mut bytes)
        .map_err(map_memory_error)?;
    let seconds = i64::from_ne_bytes(bytes[..8].try_into().expect("timespec seconds width"));
    let nanoseconds =
        i64::from_ne_bytes(bytes[8..].try_into().expect("timespec nanoseconds width"));
    if seconds < 0 || !(0..1_000_000_000).contains(&nanoseconds) {
        return Err(Errno::Invalid);
    }
    Ok(Duration::new(seconds as u64, nanoseconds as u32))
}

pub(crate) fn map_process_error(error: proc::Error) -> Errno {
    match error {
        proc::Error::Filesystem(error) => map_fs_error(error),
        proc::Error::Memory(error) => map_memory_error(error),
        proc::Error::TooManyFiles => Errno::TooManyFiles,
        proc::Error::TaskIdsExhausted => Errno::TryAgain,
        proc::Error::BadFileDescriptor => Errno::BadFileDescriptor,
        proc::Error::NoSuchProcess => Errno::NoProcess,
        proc::Error::NoChild => Errno::NoChild,
        proc::Error::Interrupted => Errno::Interrupted,
        proc::Error::PermissionDenied => Errno::Permission,
        proc::Error::PriorityDenied => Errno::Access,
        proc::Error::InvalidArgument => Errno::Invalid,
        proc::Error::InvalidElf(_) | proc::Error::UnsupportedElf => Errno::ExecFormat,
    }
}

pub(crate) fn map_memory_error(error: mem::Error) -> Errno {
    match error {
        mem::Error::OutOfMemory | mem::Error::LimitExceeded => Errno::OutOfMemory,
        mem::Error::InvalidAddress
        | mem::Error::FileEof
        | mem::Error::NotMapped
        | mem::Error::Protection
        | mem::Error::AlreadyMapped => Errno::Fault,
        mem::Error::SwapUnavailable
        | mem::Error::CorruptSwap
        | mem::Error::Io
        | mem::Error::Pmap => Errno::Io,
    }
}

pub(crate) fn map_fs_error(error: fs::Error) -> Errno {
    match error {
        fs::Error::NotFound => Errno::NoEntry,
        fs::Error::AlreadyExists => Errno::Exists,
        fs::Error::NotDirectory => Errno::NotDirectory,
        fs::Error::IllegalSeek => Errno::IllegalSeek,
        fs::Error::IsDirectory => Errno::IsDirectory,
        fs::Error::NotTty => Errno::NotTty,
        fs::Error::Interrupted => Errno::Interrupted,
        fs::Error::NotEmpty => Errno::NotEmpty,
        fs::Error::CrossDevice => Errno::CrossDevice,
        fs::Error::SymlinkLoop => Errno::Loop,
        fs::Error::NameTooLong => Errno::NameTooLong,
        fs::Error::InvalidArgument => Errno::Invalid,
        fs::Error::Unsupported => Errno::NotSupported,
        fs::Error::Busy => Errno::Busy,
        fs::Error::WouldBlock => Errno::TryAgain,
        fs::Error::NoSpace => Errno::NoSpace,
        fs::Error::FileTooLarge => Errno::FileTooLarge,
        fs::Error::PermissionDenied => Errno::Access,
        fs::Error::OperationNotPermitted => Errno::Permission,
        fs::Error::TextBusy => Errno::TextBusy,
        fs::Error::ReadOnly => Errno::ReadOnly,
        fs::Error::BadFileDescriptor => Errno::BadFileDescriptor,
        fs::Error::OutOfMemory => Errno::OutOfMemory,
        fs::Error::NoDeviceAddress => Errno::NoDeviceAddress,
        fs::Error::BrokenPipe => {
            if let Some(process) = proc::current() {
                proc::signal::send_kernel(&process, proc::signal::SIGPIPE);
            }
            Errno::BrokenPipe
        }
        fs::Error::Io => Errno::Io,
    }
}
