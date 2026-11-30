//! Disk file pagers and bounded I/O transfers.

use alloc::{
    sync::{Arc, Weak},
    vec::Vec,
};

use crate::{
    mem::{self, IoSink, IoSource, VmObject, VmPager},
    sys::sync::{Mutex, RwLock},
};

use super::{Error, Result, vnode::Vnode};

/// Preserves allocation failures and maps invalid backing I/O to a VM error.
fn pager_error(error: Error) -> mem::Error {
    match error {
        Error::OutOfMemory => mem::Error::OutOfMemory,
        _ => mem::Error::Io,
    }
}

/// Allocates a zeroed disk transfer buffer, reporting allocation failure.
pub(super) fn zeroed(length: usize) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    bytes
        .try_reserve_exact(length)
        .map_err(|_| Error::OutOfMemory)?;
    bytes.resize(length, 0);

    Ok(bytes)
}

/// Copies the visible portion of a generated file into a bounded sink.
pub(super) fn read_snapshot(bytes: &[u8], offset: u64, sink: &mut IoSink<'_>) -> Result<usize> {
    let start = offset.min(bytes.len() as u64) as usize;
    let count = sink.len().min(bytes.len() - start);

    if count != 0 {
        sink.store(0, &bytes[start..start + count])
            .map_err(|_| Error::InvalidArgument)?;
    }

    Ok(count)
}

/// Maximum staging allocation for one writable filesystem transfer.
const TRANSFER_BYTES: usize = 64 * 1024;

/// Copies data through bounded kernel buffers and preserves short reads.
pub(super) fn staged_read(
    sink: &mut IoSink<'_>,
    mut read: impl FnMut(usize, &mut [u8]) -> Result<usize>,
) -> Result<usize> {
    let mut buffer = zeroed(sink.len().min(TRANSFER_BYTES))?;
    let mut done = 0;

    while done < sink.len() {
        let capacity = buffer.len().min(sink.len() - done);
        let step = (|| {
            let count = read(done, &mut buffer[..capacity])?;
            if count > capacity {
                return Err(Error::Io);
            }

            sink.store(done, &buffer[..count])
                .map_err(|_| Error::InvalidArgument)?;
            Ok(count)
        })();

        match step {
            Ok(count) => {
                done += count;
                if count < capacity {
                    break;
                }
            }
            Err(_) if done != 0 => break,
            Err(error) => return Err(error),
        }
    }

    Ok(done)
}

/// Copies data through bounded kernel buffers and preserves short writes.
pub(super) fn staged_write(
    source: &IoSource<'_>,
    mut write: impl FnMut(usize, &[u8]) -> Result<usize>,
) -> Result<usize> {
    let mut buffer = zeroed(source.len().min(TRANSFER_BYTES))?;
    let mut done = 0;

    while done < source.len() {
        let capacity = buffer.len().min(source.len() - done);
        let step = (|| {
            source
                .load(done, &mut buffer[..capacity])
                .map_err(|_| Error::InvalidArgument)?;
            write(done, &buffer[..capacity])
        })();

        match step {
            Ok(count) => {
                done += count;
                if count < capacity {
                    break;
                }
            }
            Err(_) if done != 0 => break,
            Err(error) => return Err(error),
        }
    }

    Ok(done)
}

/// Mapping identity and buffered I/O serialization for one inode.
pub(super) struct MappedFile {
    /// Acquired before the volume lock. Pager reads only take the volume lock
    /// so buffered I/O can fault on a user mapping of the same file.
    pub transfer: RwLock<()>,
    object: Mutex<Weak<VmObject>>,
}

impl MappedFile {
    /// Initializes an inode with no active mapping.
    pub fn new() -> Self {
        Self {
            transfer: RwLock::new(()),
            object: Mutex::new(Weak::new()),
        }
    }

    /// Reuses the pager while any mapping holds it. A weak index avoids cycles
    /// when the pager retains the vnode and its backing filesystem.
    pub fn mapping(
        &self,
        size: u64,
        offset: u64,
        length: u64,
        pager: impl VmPager + 'static,
    ) -> Result<(Arc<VmObject>, u64)> {
        offset.checked_add(length).ok_or(Error::InvalidArgument)?;
        let mut object = self.object.lock();
        let object = if let Some(existing) = object.upgrade() {
            existing
        } else {
            let created = VmObject::with_pager(size, Arc::new(pager));
            *object = Arc::downgrade(&created);
            created
        };

        Ok((object, offset))
    }

    /// Reports whether a pager still pins this disk entry.
    pub fn is_mapped(&self) -> bool {
        self.object.lock().strong_count() != 0
    }

    /// Invalidates published translations after changing the backing file.
    pub fn refresh(&self, start: u64, end: u64, length: u64) {
        let object = self.object.lock().upgrade();

        if let Some(object) = object {
            object.refresh_pager(start, end, length);
        }
    }
}

/// Pins the entry and its mount until the pager and its pages go away.
pub(super) struct MappedPager<F, R> {
    // The vnode may reap an orphan when dropped and still needs the mount.
    pub vnode: Vnode,
    pub filesystem: Arc<F>,
    pub read: R,
}

impl<F, R> VmPager for MappedPager<F, R>
where
    F: Send + Sync,
    R: Fn(&Vnode, &F, u64, &mut [u8]) -> Result<usize> + Send + Sync,
{
    /// Reads file contents and initializes the page tail past EOF.
    fn read(&self, offset: u64, output: &mut [u8]) -> mem::Result<()> {
        let read =
            (self.read)(&self.vnode, &self.filesystem, offset, output).map_err(pager_error)?;
        output.get_mut(read..).ok_or(mem::Error::Io)?.fill(0);

        Ok(())
    }
}
