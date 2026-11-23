//! Adapts a module's character-device callbacks to devfs.
//!
//! This is the bridge between a driver's C operation table and the device
//! filesystem. It owns the translation in both directions: kernel buffers and
//! results become pointers and status codes on the way in, and driver status
//! codes become filesystem errors on the way out.
//!
//! Each node keeps a reference to the module that created it and pins that
//! module for the duration of every callback, so a driver's code cannot be
//! unloaded while userspace is inside one of its operations.

use crate::sys::event::EventSource;

use alloc::{sync::Arc, vec::Vec};
use core::{
    ffi::c_void,
    mem::{MaybeUninit, size_of},
};

use crate::{
    fs::{
        Error as FsError, IoctlContext, PollEvents, Result as FsResult,
        devfs::{self, DevNodeId, DeviceNodeKind, DeviceNodeOps, read_windows, write_windows},
    },
    mem::{IoSink, IoSource},
    sys::event::Event,
};

use super::super::{
    error::{self, Error, Result},
    module::{self, Module},
};

/// Value used for character nodes by the driver ABI.
pub(super) const CHARACTER: u32 = 1;

/// Operations a driver implements for a device node.
///
/// Callback entries are optional. The adapter supplies defaults for common
/// file operations and reports unsupported I/O when the corresponding read
/// or write callback is missing.
#[repr(C)]
pub struct NodeOps {
    /// Size of this table, allowing later revisions to append entries.
    pub size: u32,
    /// Context passed to every callback.
    pub context: *mut c_void,
    /// Creates per-open state and returns an opaque handle.
    pub open: Option<unsafe extern "C" fn(*mut c_void, u32, *mut usize) -> i32>,
    /// Releases per-open state.
    pub close: Option<unsafe extern "C" fn(*mut c_void, usize, u32)>,
    /// Returns the initial file offset for a new open.
    pub initial_offset: Option<unsafe extern "C" fn(*mut c_void, usize, u32) -> i64>,
    /// Reads bytes. Negative results are status codes.
    pub read: Option<unsafe extern "C" fn(*mut c_void, usize, u64, *mut u8, usize, u32) -> i64>,
    /// Writes bytes. Negative results are status codes.
    pub write: Option<unsafe extern "C" fn(*mut c_void, usize, u64, *const u8, usize, u32) -> i64>,
    /// Returns the device's logical size in bytes.
    pub size_bytes: Option<unsafe extern "C" fn(*mut c_void) -> u64>,
    /// Flushes pending state to hardware.
    pub sync: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
    /// Reports which of the requested events are ready.
    pub poll: Option<unsafe extern "C" fn(*mut c_void, usize, u64, u16, u32) -> i64>,
    /// Performs a device-specific control operation.
    pub ioctl: Option<
        unsafe extern "C" fn(
            *mut c_void,
            usize,
            *const IoctlIdentity,
            u64,
            u64,
            *mut u8,
            usize,
        ) -> i64,
    >,
    /// Returns an event signalled while the device is readable.
    pub readable_event: Option<unsafe extern "C" fn(*mut c_void, usize) -> usize>,
    /// Returns an event signalled while the device is writable.
    pub writable_event: Option<unsafe extern "C" fn(*mut c_void, usize) -> usize>,
    /// Returns an event signalled after the device hangs up.
    pub hangup_event: Option<unsafe extern "C" fn(*mut c_void, usize) -> usize>,
    /// Optional terminal state, appended after the legacy table prefix.
    pub terminal_state: Option<unsafe extern "C" fn(*mut c_void, *mut TerminalStateRecord) -> i32>,
}

/// Stable terminal state record used by module-backed device nodes.
#[repr(C)]
pub struct TerminalStateRecord {
    /// Controlling session identifier.
    pub session: i32,
    /// Foreground process group identifier.
    pub foreground_group: i32,
    /// Whether background writes should stop the caller.
    pub stop_background_output: u8,
    /// Reserved for layout stability.
    pub reserved: [u8; 3],
}

/// Caller identity supplied to a control operation.
#[repr(C)]
pub struct IoctlIdentity {
    /// Calling process identifier.
    pub process: u64,
    /// Calling process group.
    pub group: i32,
    /// Calling session.
    pub session: i32,
    /// Whether the caller leads its session.
    pub session_leader: u8,
}

/// A device node backed by a driver's operation table.
struct Node {
    /// Owned copy of the declared callback table, including zeroed optional extensions.
    ops: NodeOps,
    /// Module that supplies the callback code and receives the lease for each open file.
    owner: Option<Arc<Module>>,
}

// SAFETY: the operation table and context belong to the owning module, which
// cannot unload until the node is removed.
unsafe impl Send for Node {}
// SAFETY: the ABI requires node operations to tolerate concurrent invocation
// from several file descriptions.
unsafe impl Sync for Node {}

impl Node {
    /// Keeps the module resident for an ordinary device callback.
    fn pin(&self) -> FsResult<module::ModuleGuard> {
        module::pin_owner(self.owner.as_ref(), false).map_err(|_| FsError::Io)
    }

    /// Calls the optional event provider and retains the returned event for polling.
    fn event(
        &self,
        callback: Option<unsafe extern "C" fn(*mut c_void, usize) -> usize>,
        file_context: usize,
    ) -> Option<Arc<Event>> {
        let callback = callback?;
        let _pin = self.pin().ok()?;
        // SAFETY: registration validated the callback.
        let pointer = unsafe { callback(self.ops.context, file_context) };
        super::events::resolve(pointer)
    }

    /// Reads the optional terminal state while the provider module stays active.
    fn terminal_state_value(&self) -> Option<crate::fs::vnode::TerminalState> {
        let callback = self.ops.terminal_state?;
        let _pin = self.pin().ok()?;
        let mut state = TerminalStateRecord {
            session: 0,
            foreground_group: 0,
            stop_background_output: 0,
            reserved: [0; 3],
        };
        // SAFETY: the callback table was validated at registration and the
        // output record remains writable for this call.
        let status = unsafe { callback(self.ops.context, &raw mut state) };
        (status == error::STATUS_OK).then_some(crate::fs::vnode::TerminalState {
            session: state.session,
            foreground_group: state.foreground_group,
            stop_background_output: state.stop_background_output != 0,
        })
    }
}

/// Readable prefix of a node callback table before terminal state was added.
const NODE_OPS_LEGACY_SIZE: usize = core::mem::offset_of!(NodeOps, terminal_state);

/// Copies a size-prefixed module node table without reading beyond it.
///
/// # Safety
///
/// `operations` must identify a readable table containing its declared
/// legacy prefix.
unsafe fn copy_node_ops(operations: *const NodeOps) -> Result<NodeOps> {
    if operations.is_null() {
        return Err(Error::InvalidArgument);
    }
    // SAFETY: the size field is the mandatory first member of every table.
    let declared = unsafe { (*operations).size as usize };
    if declared < NODE_OPS_LEGACY_SIZE {
        return Err(Error::InvalidArgument);
    }
    // Only copy the optional callback if the prefix includes its whole pointer.
    let copied = if declared >= size_of::<NodeOps>() {
        size_of::<NodeOps>()
    } else {
        NODE_OPS_LEGACY_SIZE
    };
    let mut table = MaybeUninit::<NodeOps>::zeroed();
    // SAFETY: `copied` is bounded by both the declared source and destination.
    unsafe {
        core::ptr::copy_nonoverlapping(
            operations.cast::<u8>(),
            table.as_mut_ptr().cast::<u8>(),
            copied,
        );
        Ok(table.assume_init())
    }
}

/// Converts a driver byte count or negative status into a filesystem result.
fn signed_result(value: i64) -> FsResult<usize> {
    if value < 0 {
        Err(Error::from_status(value as i32).into())
    } else {
        Ok(value as usize)
    }
}

impl DeviceNodeOps for Node {
    /// Asks the driver for a new file's starting offset, defaulting to zero.
    fn initial_offset(&self, file_context: usize, flags: u32) -> FsResult<u64> {
        let Some(callback) = self.ops.initial_offset else {
            return Ok(0);
        };
        let _pin = self.pin()?;
        // SAFETY: registration validated the callback.
        let value = unsafe { callback(self.ops.context, file_context, flags) };
        if value < 0 {
            return Err(Error::from_status(value as i32).into());
        }
        Ok(value as u64)
    }

    /// Acquires a module lease before opening driver state and releases it if open fails.
    fn open(&self, flags: u32) -> FsResult<usize> {
        // A successful open retains the driver until its matching close.
        // Rollback can therefore never free resources still used by close.
        if let Some(owner) = &self.owner {
            owner.begin_lease().map_err(FsError::from)?;
        }

        let result = if let Some(callback) = self.ops.open {
            let mut file_context = 0usize;
            // SAFETY: the open lease retains the registered callback and the
            // output pointer addresses local storage that outlives the call.
            let status = unsafe { callback(self.ops.context, flags, &raw mut file_context) };
            error::from_status(status)
                .map(|()| file_context)
                .map_err(FsError::from)
        } else {
            Ok(0)
        };

        if result.is_err()
            && let Some(owner) = &self.owner
        {
            owner.end_lease();
        }
        result
    }

    /// Runs the matching close callback before releasing the open file's module lease.
    fn close(&self, file_context: usize, flags: u32) {
        if let Some(callback) = self.ops.close {
            // SAFETY: even during rollback the matching open still holds
            // its lease until this callback returns.
            unsafe { callback(self.ops.context, file_context, flags) };
        }
        if let Some(owner) = &self.owner {
            owner.end_lease();
        }
    }

    /// Reads through bounded devfs windows with the open file context and flags.
    fn read_at_with_flags(
        &self,
        file_context: usize,
        offset: u64,
        sink: &mut IoSink<'_>,
        flags: u32,
    ) -> FsResult<usize> {
        let callback = self.ops.read.ok_or(FsError::Unsupported)?;
        let _pin = self.pin()?;

        read_windows(sink, offset, flags, |offset, window, flags| {
            // SAFETY: registration validated the callback, and the window
            // pointer and length describe memory owned by the caller for the
            // duration of this call.
            let value = unsafe {
                callback(
                    self.ops.context,
                    file_context,
                    offset,
                    window.as_mut_ptr(),
                    window.len(),
                    flags,
                )
            };
            signed_result(value)
        })
    }

    /// Reads without per-open state or flags.
    fn read_at(&self, offset: u64, sink: &mut IoSink<'_>) -> FsResult<usize> {
        self.read_at_with_flags(0, offset, sink, 0)
    }

    /// Writes through bounded devfs windows with the open file context and flags.
    fn write_at_with_flags(
        &self,
        file_context: usize,
        offset: u64,
        source: &IoSource<'_>,
        flags: u32,
    ) -> FsResult<usize> {
        let callback = self.ops.write.ok_or(FsError::Unsupported)?;
        let _pin = self.pin()?;

        write_windows(source, offset, flags, |offset, window, flags| {
            // SAFETY: registration validated the callback, and the window
            // pointer and length describe memory owned by the caller for the
            // duration of this call.
            let value = unsafe {
                callback(
                    self.ops.context,
                    file_context,
                    offset,
                    window.as_ptr(),
                    window.len(),
                    flags,
                )
            };
            signed_result(value)
        })
    }

    /// Writes without per-open state or flags.
    fn write_at(&self, offset: u64, source: &IoSource<'_>) -> FsResult<usize> {
        self.write_at_with_flags(0, offset, source, 0)
    }

    /// Asks the pinned driver which requested events are ready.
    fn poll(
        &self,
        file_context: usize,
        offset: u64,
        events: PollEvents,
        flags: u32,
    ) -> FsResult<PollEvents> {
        let Some(callback) = self.ops.poll else {
            return Ok(PollEvents::empty());
        };
        let _pin = self.pin()?;
        // SAFETY: registration validated the callback.
        let value =
            unsafe { callback(self.ops.context, file_context, offset, events.bits(), flags) };
        if value < 0 {
            return Err(Error::from_status(value as i32).into());
        }
        Ok(PollEvents::from_bits_truncate(value as u16))
    }

    /// Retains the requested readiness events and includes the hangup event when supplied.
    fn poll_events<'a>(
        &'a self,
        file_context: usize,
        events: PollEvents,
        output: &mut Vec<EventSource<'a>>,
    ) -> bool {
        let mut registered = false;
        if events.intersects(PollEvents::IN | PollEvents::RDNORM)
            && let Some(event) = self.event(self.ops.readable_event, file_context)
        {
            output.push((event).into());
            registered = true;
        }

        if events.intersects(PollEvents::OUT | PollEvents::WRNORM)
            && let Some(event) = self.event(self.ops.writable_event, file_context)
        {
            output.push((event).into());
            registered = true;
        }

        if let Some(event) = self.event(self.ops.hangup_event, file_context) {
            output.push((event).into());
            registered = true;
        }
        registered
    }

    /// Returns the byte size advertised by a live driver or zero when unavailable.
    fn size(&self) -> u64 {
        let Some(callback) = self.ops.size_bytes else {
            return 0;
        };
        let Ok(_pin) = self.pin() else {
            return 0;
        };
        // SAFETY: registration validated the callback.
        unsafe { callback(self.ops.context) }
    }

    /// Flushes through the optional driver callback while pinning its module.
    fn sync(&self) -> FsResult<()> {
        let Some(callback) = self.ops.sync else {
            return Ok(());
        };
        let _pin = self.pin()?;
        // SAFETY: registration validated the callback.
        error::from_status(unsafe { callback(self.ops.context) }).map_err(FsError::from)
    }

    /// Copies caller identity into the C ABI record and invokes the driver's control callback.
    fn ioctl(
        &self,
        file_context: usize,
        context: IoctlContext,
        request: u64,
        value: u64,
        argument: &mut [u8],
    ) -> FsResult<u64> {
        let callback = self.ops.ioctl.ok_or(FsError::NotTty)?;
        let _pin = self.pin()?;
        let identity = IoctlIdentity {
            process: context.process_id as u64,
            group: context.process_group,
            session: context.session_id,
            session_leader: u8::from(context.is_session_leader),
        };
        // SAFETY: registration validated the callback, and both the identity
        // and argument buffer outlive the call.
        let result = unsafe {
            callback(
                self.ops.context,
                file_context,
                &raw const identity,
                request,
                value,
                argument.as_mut_ptr(),
                argument.len(),
            )
        };
        if result < 0 {
            return Err(Error::from_status(result as i32).into());
        }
        Ok(result as u64)
    }

    /// Returns the driver-reported terminal state for job control.
    fn terminal_state(&self) -> Option<crate::fs::vnode::TerminalState> {
        self.terminal_state_value()
    }
}

/// Publishes a character node backed by a module's operation table.
///
/// # Safety
///
/// The table must contain its declared readable prefix. Its callbacks must
/// follow the node ABI and stay executable until the node is removed.
pub(super) unsafe fn publish(
    owner: Option<&Arc<Module>>,
    parent: DevNodeId,
    name: &[u8],
    mode: u16,
    operations: *const NodeOps,
) -> Result<DevNodeId> {
    // SAFETY: the caller supplies a readable size-prefixed operation table.
    let ops = unsafe { copy_node_ops(operations) }?;
    Ok(devfs::global()?.create_device(
        module::devfs_owner(owner),
        parent,
        name,
        DeviceNodeKind::Character,
        mode,
        Arc::new(Node {
            ops,
            owner: owner.cloned(),
        }),
    )?)
}
