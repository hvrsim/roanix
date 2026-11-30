//! Named-pipe open descriptions for memory-backed FIFO inodes.

use super::{Error, OpenFlags, PollEvents, Result};
use crate::{
    mem::{IoSink, IoSource},
    proc::pipe::{NamedPipe, PipeEnd, PipeError},
    sys::{event::EventSource, sync::Mutex},
};
use alloc::{collections::BTreeMap, sync::Arc, vec::Vec};
use core::sync::atomic::{AtomicUsize, Ordering};

/// Named pipe shared by all opens of a FIFO inode. The endpoint map owns
/// each successful open until its file description closes.
pub(super) struct Fifo {
    pipe: NamedPipe,
    opens: Mutex<BTreeMap<usize, Arc<PipeEnd>>>,
    next: AtomicUsize,
}

impl Fifo {
    /// Creates an empty FIFO with no readers or writers.
    pub fn new() -> Self {
        Self {
            pipe: NamedPipe::new(),
            opens: Mutex::new(BTreeMap::new()),
            next: AtomicUsize::new(1),
        }
    }

    /// Opens the requested endpoints and records their handle for later I/O.
    pub fn open(&self, flags: u32) -> Result<usize> {
        let flags = OpenFlags::from_bits_retain(flags);
        let id = self
            .next
            .try_update(Ordering::Relaxed, Ordering::Relaxed, |n| n.checked_add(1))
            .map_err(|_| Error::NoSpace)?;

        let pipe = self
            .pipe
            .open(
                flags.contains(OpenFlags::READ),
                flags.contains(OpenFlags::WRITE),
                flags.contains(OpenFlags::NONBLOCK),
            )
            .map_err(error)?;
        self.opens.lock().insert(id, pipe);

        Ok(id)
    }

    /// Removes the handle before releasing the endpoint and waking its peers.
    pub fn close(&self, id: usize) {
        let endpoint = self.opens.lock().remove(&id);

        // Closing the last endpoint wakes waiters under the pipe state lock.
        drop(endpoint);
    }

    /// Pins the endpoint for a callback without holding the map lock.
    fn endpoint(&self, id: usize) -> Result<Arc<PipeEnd>> {
        self.opens
            .lock()
            .get(&id)
            .cloned()
            .ok_or(Error::BadFileDescriptor)
    }

    /// Reads bytes using the description’s current blocking mode.
    pub fn read(&self, id: usize, sink: &mut IoSink<'_>, flags: u32) -> Result<usize> {
        let nonblocking = OpenFlags::from_bits_retain(flags).contains(OpenFlags::NONBLOCK);
        self.endpoint(id)?
            .read_with_mode(sink, Some(nonblocking))
            .map_err(error)
    }

    /// Writes bytes using the description’s current blocking mode.
    pub fn write(&self, id: usize, source: &IoSource<'_>, flags: u32) -> Result<usize> {
        let nonblocking = OpenFlags::from_bits_retain(flags).contains(OpenFlags::NONBLOCK);
        self.endpoint(id)?
            .write_with_mode(source, Some(nonblocking))
            .map_err(error)
    }

    /// Returns the requested readiness for an open endpoint.
    pub fn poll(&self, id: usize, events: PollEvents) -> Result<PollEvents> {
        Ok(self.endpoint(id)?.poll(events))
    }

    /// Collects wake sources for a subsequent readiness scan.
    pub fn events<'a>(
        &self,
        id: usize,
        events: PollEvents,
        output: &mut Vec<EventSource<'a>>,
    ) -> bool {
        if let Ok(pipe) = self.endpoint(id) {
            pipe.poll_events(events, output);
        }
        true
    }
}

/// Translates pipe failures to their filesystem error values.
fn error(error: PipeError) -> Error {
    match error {
        PipeError::NoReader => Error::NoDeviceAddress,
        PipeError::BadDescriptor => Error::BadFileDescriptor,
        PipeError::TryAgain => Error::WouldBlock,
        PipeError::BrokenPipe => Error::BrokenPipe,
        PipeError::Fault => Error::InvalidArgument,
        PipeError::Interrupted => Error::Interrupted,
    }
}
