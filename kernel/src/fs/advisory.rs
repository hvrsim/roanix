//! Advisory locks on VFS inode identities.
//!
//! Descriptor-table mutations acquire the lock table in that order. Waiters
//! release both before sleeping. BSD locks inhabit a separate namespace from
//! the POSIX and open-file-description byte-range locks.

use alloc::{collections::BTreeMap, sync::Arc, vec::Vec};

use super::{OpenFlags, VnodeKey, file::OpenFile};
use crate::{
    mem::VirtAddr,
    proc::{Descriptor, Process},
    sys::{
        event::{Event, EventListener},
        sched,
        sync::Mutex,
    },
    syscall::{Errno, Result, current_process, map_fs_error, map_memory_error},
};

pub(super) const F_GETLK: u64 = 5;
pub(super) const F_SETLK: u64 = 6;
pub(super) const F_SETLKW: u64 = 7;
pub(super) const F_OFD_GETLK: u64 = 36;
pub(super) const F_OFD_SETLK: u64 = 37;
pub(super) const F_OFD_SETLKW: u64 = 38;

const F_RDLCK: i16 = 0;
const F_WRLCK: i16 = 1;
const F_UNLCK: i16 = 2;
const LOCK_SH: u64 = 1;
const LOCK_EX: u64 = 2;
const LOCK_NB: u64 = 4;
const LOCK_UN: u64 = 8;
const OFFSET_LIMIT: u64 = i64::MAX as u64 + 1;
const FLOCK_RECORD_SIZE: usize = 32;

#[derive(Clone, Copy, Eq, PartialEq)]
enum Owner {
    Process(usize),
    Description(usize),
    Bsd(usize),
}

impl Owner {
    fn is_bsd(self) -> bool {
        matches!(self, Self::Bsd(_))
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Kind {
    Read,
    Write,
}

impl Kind {
    fn abi(self) -> i16 {
        match self {
            Self::Read => F_RDLCK,
            Self::Write => F_WRLCK,
        }
    }
}

#[derive(Clone, Copy)]
struct Record {
    owner: Owner,
    kind: Kind,
    start: u64,
    end: u64,
}

impl Record {
    fn overlaps(self, other: Self) -> bool {
        self.start < other.end && other.start < self.end
    }

    fn conflicts(self, other: Self) -> bool {
        self.owner != other.owner
            && self.owner.is_bsd() == other.owner.is_bsd()
            && (self.kind == Kind::Write || other.kind == Kind::Write)
            && self.overlaps(other)
    }
}

/// A pending POSIX request used for process-to-process deadlock detection.
#[derive(Clone, Copy)]
struct Wait {
    key: VnodeKey,
    request: Record,
}

struct Table {
    files: BTreeMap<VnodeKey, Vec<Record>>,
    waiting: BTreeMap<usize, Wait>,
}

static TABLE: Mutex<Table> = Mutex::new(Table {
    files: BTreeMap::new(),
    waiting: BTreeMap::new(),
});
static CHANGED: Event = Event::new();

struct Waiter(usize);

impl Drop for Waiter {
    fn drop(&mut self) {
        TABLE.lock().waiting.remove(&self.0);
    }
}

impl Table {
    fn conflicts(&self, key: VnodeKey, request: Record) -> impl Iterator<Item = Record> + '_ {
        self.files
            .get(&key)
            .into_iter()
            .flatten()
            .copied()
            .filter(move |other| request.conflicts(*other))
    }

    /// Tests the current process wait graph. OFD and BSD waits have no process
    /// owner and are excluded, as are nonblocking POSIX requests.
    fn check_deadlock(&self, wait: Wait, pid: usize) -> Result<()> {
        let mut pending = Vec::new();
        let mut visited = Vec::new();
        let mut next = Some(wait);

        while let Some(wait) = next {
            for blocker in self.conflicts(wait.key, wait.request) {
                let Owner::Process(other) = blocker.owner else {
                    continue;
                };

                if other == pid {
                    return Err(Errno::Deadlock);
                }

                if !visited.contains(&other) {
                    visited.try_reserve(1).map_err(|_| Errno::OutOfMemory)?;
                    visited.push(other);
                    for wait in self
                        .waiting
                        .values()
                        .filter(|wait| wait.request.owner == Owner::Process(other))
                    {
                        pending.try_reserve(1).map_err(|_| Errno::OutOfMemory)?;
                        pending.push(*wait);
                    }
                }
            }

            next = pending.pop();
        }

        Ok(())
    }
}

/// Replaces overlapping locks owned by the caller. Their ranges are disjoint,
/// so at most one old range splits into two. Reserve before changing the table.
fn replace(records: &mut Vec<Record>, mut request: Record, unlock: bool) -> Result<()> {
    let extra = if !unlock {
        2
    } else {
        usize::from(records.iter().any(|record| {
            record.owner == request.owner
                && record.start < request.start
                && request.end < record.end
        }))
    };
    records.try_reserve(extra).map_err(|_| Errno::OutOfMemory)?;

    for index in (0..records.len()).rev() {
        let old = records[index];
        if old.owner != request.owner || !old.overlaps(request) {
            continue;
        }

        if old.start < request.start && request.end < old.end {
            records[index].end = request.start;
            records.push(Record {
                start: request.end,
                ..old
            });
        } else if old.start < request.start {
            records[index].end = request.start;
        } else if request.end < old.end {
            records[index].start = request.end;
        } else {
            records.swap_remove(index);
        }
    }

    if !unlock {
        // Coalesce adjacent intervals of the new type. Old ranges of the same
        // type were already coalesced, so growing the new interval is enough.
        records.retain(|old| {
            if old.owner == request.owner
                && old.kind == request.kind
                && (old.end == request.start || old.start == request.end)
            {
                request.start = request.start.min(old.start);
                request.end = request.end.max(old.end);
                false
            } else {
                true
            }
        });
        records.push(request);
    }

    Ok(())
}

fn release(table: &mut Table, key: VnodeKey, matches: impl Fn(Record) -> bool) -> bool {
    let Some(records) = table.files.get_mut(&key) else {
        return false;
    };
    let old_len = records.len();
    records.retain(|record| !matches(*record));
    let changed = records.len() != old_len;

    if records.is_empty() {
        table.files.remove(&key);
    }

    changed
}

/// A POSIX record lock is released when its process closes any fd for the inode.
/// The caller wakes waiters after releasing the process descriptor table.
pub(crate) fn close_process_file(file: &OpenFile, pid: usize) -> bool {
    let key = file.vnode().key();
    let owner = Owner::Process(pid);
    let mut table = TABLE.lock();
    let changed = release(&mut table, key, |record| record.owner == owner);
    changed
        || table
            .waiting
            .values()
            .any(|wait| wait.key == key && wait.request.owner == owner)
}

/// Wakes contenders after a lock change or a pending POSIX descriptor close.
pub(crate) fn wake_waiters() {
    CHANGED.wake_all();
}

/// BSD and OFD locks last until the shared open description is released.
pub(super) fn close_description(file: &OpenFile) {
    let id = description(file);
    let changed = release(
        &mut TABLE.lock(),
        file.vnode().key(),
        |record| matches!(record.owner, Owner::Bsd(value) | Owner::Description(value) if value == id),
    );
    if changed {
        wake_waiters();
    }
}

fn description(file: &OpenFile) -> usize {
    core::ptr::from_ref(file) as usize
}

/// Attempts to apply a request under the table lock. A false result asks the
/// caller to sleep on the event it observed before checking the table.
fn attempt(
    key: VnodeKey,
    request: Record,
    unlock: bool,
    blocking: bool,
    waiter: Option<&Waiter>,
) -> Result<bool> {
    let mut table = TABLE.lock();
    if let Some(waiter) = waiter {
        table.waiting.remove(&waiter.0);
    }

    if !unlock && table.conflicts(key, request).next().is_some() {
        if !blocking {
            return Err(Errno::TryAgain);
        }
        if let (Some(waiter), Owner::Process(pid)) = (waiter, request.owner) {
            let wait = Wait { key, request };
            table.check_deadlock(wait, pid)?;
            table.waiting.insert(waiter.0, wait);
        }

        return Ok(false);
    }

    if unlock && !table.files.contains_key(&key) {
        return Ok(true);
    }
    let records = table.files.entry(key).or_default();
    let result = replace(records, request, unlock);
    if records.is_empty() {
        table.files.remove(&key);
    }
    result?;

    Ok(true)
}

fn wait_interruptibly(process: &Process, ready: EventListener<'_>) -> Result<()> {
    let interrupt = process.interrupt_event().listen();
    if process.is_exited() || process.prepare_interrupt_wait() {
        return Err(Errno::Interrupted);
    }

    EventListener::wait_any(&[ready, interrupt]);
    Ok(())
}

/// Pins an open description through one syscall. Closing its fd can release
/// process locks immediately, while description locks retain this active use.
struct FileHandle(Arc<OpenFile>);

impl core::ops::Deref for FileHandle {
    type Target = OpenFile;

    fn deref(&self) -> &OpenFile {
        &self.0
    }
}

impl Drop for FileHandle {
    fn drop(&mut self) {
        self.0.release_lock_handle();
    }
}

fn file(process: &Process, fd: i32) -> Result<FileHandle> {
    process
        .with_descriptor(fd, |descriptor| match descriptor {
            Descriptor::File(file) if !file.is_path() => {
                file.retain_lock_handle();
                Ok(FileHandle(file.clone()))
            }
            Descriptor::File(_) => Err(Errno::BadFileDescriptor),
            _ => Err(Errno::NotSupported),
        })
        .ok_or(Errno::BadFileDescriptor)?
}

crate::syscall_handler! {
    /// Sets a whole-file BSD advisory lock on an open description.
    syscall_file_flock(_frame, fd: i32 = 0, operation: u64 = 1) {
        let mode = operation & !LOCK_NB;
        let (kind, unlock) = match mode {
            LOCK_SH => (Kind::Read, false),
            LOCK_EX => (Kind::Write, false),
            LOCK_UN => (Kind::Read, true),
            _ => return Err(Errno::Invalid),
        };
        let process = current_process()?;
        let file = file(&process, fd)?;
        let key = file.vnode().key();
        let request = Record {
            owner: Owner::Bsd(description(&file)),
            kind,
            start: 0,
            end: OFFSET_LIMIT,
        };
        let blocking = operation & LOCK_NB == 0;

        // BSD conversion releases the previous mode before trying the new one.
        if !unlock {
            let changed = release(&mut TABLE.lock(), key, |old| {
                old.owner == request.owner && old.kind != kind
            });
            if changed {
                wake_waiters();
            }
        }

        loop {
            let ready = CHANGED.listen();
            if attempt(key, request, unlock, blocking, None)? {
                wake_waiters();
                return Ok(0);
            }

            wait_interruptibly(&process, ready)?;
        }
    }
}

/// Decodes the 64-bit libc flock layout without reading userspace padding as
/// a Rust type. Offsets are normalized once and kept fixed during a wait.
fn decode(
    bytes: &[u8; FLOCK_RECORD_SIZE],
    file: &OpenFile,
    owner: Owner,
) -> Result<(Record, bool)> {
    let kind = i16::from_ne_bytes([bytes[0], bytes[1]]);
    let whence = i16::from_ne_bytes([bytes[2], bytes[3]]);
    let start = i64::from_ne_bytes(bytes[8..16].try_into().unwrap());
    let len = i64::from_ne_bytes(bytes[16..24].try_into().unwrap());
    let base = match whence {
        0 => 0,
        1 => file.current_offset().map_err(map_fs_error)?,
        2 => file.getattr().map_err(map_fs_error)?.size,
        _ => return Err(Errno::Invalid),
    };
    let start = i64::try_from(base)
        .ok()
        .and_then(|base| base.checked_add(start))
        .ok_or(Errno::Overflow)?;
    let first = start.checked_add(len.min(0)).ok_or(Errno::Overflow)?;
    if first < 0 {
        return Err(Errno::Invalid);
    }

    let end = if len < 0 {
        start as u64
    } else if len == 0 {
        OFFSET_LIMIT
    } else {
        (start as u64)
            .checked_add(len as u64)
            .filter(|&end| end <= OFFSET_LIMIT)
            .ok_or(Errno::Overflow)?
    };

    let unlock = kind == F_UNLCK;
    let kind = match kind {
        F_RDLCK | F_UNLCK => Kind::Read,
        F_WRLCK => Kind::Write,
        _ => return Err(Errno::Invalid),
    };

    Ok((
        Record {
            owner,
            kind,
            start: first as u64,
            end,
        },
        unlock,
    ))
}

/// Dispatches POSIX and open-file-description record-lock commands.
pub(super) fn fcntl(process: &Process, fd: i32, command: u64, argument: u64) -> Result<u64> {
    let file = file(process, fd)?;
    let key = file.vnode().key();
    let space = process.address_space();
    let address = VirtAddr::new(argument);
    let mut bytes = [0; FLOCK_RECORD_SIZE];
    space
        .read_user(address, &mut bytes)
        .map_err(map_memory_error)?;

    let ofd = matches!(command, F_OFD_GETLK | F_OFD_SETLK | F_OFD_SETLKW);
    let owner = if ofd {
        if bytes[24..28] != [0; 4] {
            return Err(Errno::Invalid);
        }
        Owner::Description(description(&file))
    } else {
        Owner::Process(process.pid())
    };
    let (request, unlock) = decode(&bytes, &file, owner)?;

    if matches!(command, F_GETLK | F_OFD_GETLK) {
        if unlock {
            return Err(Errno::Invalid);
        }

        let conflict = TABLE
            .lock()
            .conflicts(key, request)
            .min_by_key(|lock| lock.start);
        if let Some(lock) = conflict {
            let pid = match lock.owner {
                Owner::Process(pid) => pid as i32,
                _ => -1,
            };
            let len = if lock.end == OFFSET_LIMIT {
                0
            } else {
                (lock.end - lock.start) as i64
            };

            bytes[0..2].copy_from_slice(&lock.kind.abi().to_ne_bytes());
            bytes[2..4].copy_from_slice(&0i16.to_ne_bytes());
            bytes[8..16].copy_from_slice(&(lock.start as i64).to_ne_bytes());
            bytes[16..24].copy_from_slice(&len.to_ne_bytes());
            bytes[24..28].copy_from_slice(&pid.to_ne_bytes());
        } else {
            bytes[0..2].copy_from_slice(&F_UNLCK.to_ne_bytes());
        }

        space
            .write_user(address, &bytes)
            .map_err(map_memory_error)?;
        return Ok(0);
    }

    if !unlock {
        let required = match request.kind {
            Kind::Read => OpenFlags::READ,
            Kind::Write => OpenFlags::WRITE,
        };
        if !file.flags().contains(required) {
            return Err(Errno::BadFileDescriptor);
        }
    }

    let blocking = matches!(command, F_SETLKW | F_OFD_SETLKW);
    let waiter = (blocking && !ofd).then(|| Waiter(sched::current_thread() as usize));

    loop {
        let ready = CHANGED.listen();
        let acquired = if ofd {
            attempt(key, request, unlock, blocking, None)?
        } else {
            process
                .with_descriptor(fd, |entry| {
                    if !matches!(entry, Descriptor::File(current) if Arc::ptr_eq(current, &file.0))
                    {
                        return Err(Errno::BadFileDescriptor);
                    }

                    attempt(key, request, unlock, blocking, waiter.as_ref())
                })
                .ok_or(Errno::BadFileDescriptor)??
        };

        if acquired {
            wake_waiters();
            return Ok(0);
        }
        wait_interruptibly(process, ready)?;
    }
}
