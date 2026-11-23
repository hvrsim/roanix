//! Kernel-owned null, zero, and random pseudo-devices.

use alloc::sync::Arc;

use crate::{
    fs::{
        Error, IoctlContext, PollEvents, Result,
        devfs::{self, DeviceNodeKind, DeviceNodeOps, OwnerId},
    },
    mem::{IoSink, IoSource},
};

/// Selects the I/O behavior of a kernel-owned character node.
#[derive(Copy, Clone)]
enum Kind {
    /// Returns EOF on read and discards writes.
    Null,
    /// Returns zero-filled bytes on read and discards writes.
    Zero,
    /// Produces random bytes and mixes writes into the kernel generator.
    Random,
}

/// Shared devfs operations parameterized by the node's data source.
struct Special(
    /// I/O policy applied to reads and writes on this node.
    Kind,
);

impl DeviceNodeOps for Special {
    /// Serves the selected source, using bounded user-memory windows for random output.
    fn read_at(&self, _offset: u64, sink: &mut IoSink<'_>) -> Result<usize> {
        match self.0 {
            Kind::Null => Ok(0),
            Kind::Zero => {
                sink.fill_zero(0, sink.len())
                    .map_err(|_| Error::InvalidArgument)?;
                Ok(sink.len())
            }
            Kind::Random => {
                let length = sink.len();
                let mut done = 0;
                let mut buffer = [0u8; 256];
                while done < length {
                    let mut window = sink
                        .window(done, (length - done).min(buffer.len()))
                        .map_err(|_| Error::InvalidArgument)?;
                    if window.is_empty() {
                        break;
                    }
                    let count = window.len();
                    crate::sys::random::fill_bytes(&mut buffer[..count]);
                    window.copy_from_slice(&buffer[..count]);
                    done += count;
                }
                Ok(done)
            }
        }
    }

    /// Consumes writes and mixes their contents into the random generator when requested.
    fn write_at(&self, _offset: u64, source: &IoSource<'_>) -> Result<usize> {
        if matches!(self.0, Kind::Random) {
            let length = source.len();
            let mut done = 0;
            let mut buffer = [0u8; 256];
            while done < length {
                let window = source
                    .window(done, (length - done).min(buffer.len()))
                    .map_err(|_| Error::InvalidArgument)?;
                if window.is_empty() {
                    break;
                }
                let count = window.len();
                window.copy_to_slice(&mut buffer[..count]);
                crate::sys::random::mix_bytes(&buffer[..count]);
                done += count;
            }
            return Ok(done);
        }
        Ok(source.len())
    }

    /// Reports ordinary read and write readiness without waiting for an event.
    fn poll(
        &self,
        _file_context: usize,
        _offset: u64,
        events: PollEvents,
        _flags: u32,
    ) -> Result<PollEvents> {
        Ok(events & (PollEvents::IN | PollEvents::RDNORM | PollEvents::OUT | PollEvents::WRNORM))
    }

    /// Rejects device control requests because these byte streams expose none.
    fn ioctl(
        &self,
        _file_context: usize,
        _context: IoctlContext,
        _request: u64,
        _value: u64,
        _argument: &mut [u8],
    ) -> Result<u64> {
        Err(Error::NotTty)
    }
}

/// Installs a named pseudo-device under the kernel-owned devfs root.
fn publish(name: &[u8], kind: Kind) -> Result<()> {
    let devfs = devfs::global()?;
    devfs.create_device(
        OwnerId::KERNEL,
        devfs.root_id(),
        name,
        DeviceNodeKind::Character,
        0o666,
        Arc::new(Special(kind)),
    )?;
    Ok(())
}

/// Publishes the null, zero, random, and urandom nodes during device setup.
pub(super) fn init() -> Result<()> {
    publish(b"null", Kind::Null)?;
    publish(b"zero", Kind::Zero)?;
    publish(b"random", Kind::Random)?;
    publish(b"urandom", Kind::Random)
}
