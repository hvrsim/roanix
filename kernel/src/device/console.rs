//! Terminal registration.
//!
//! A driver that owns a byte-oriented console supplies the operations in
//! [`ConsoleOps`]. The shared line discipline in [`super::tty`] implements
//! canonical editing, echo, and job control for the published TTY.
//!
//! Devfs owns the published node. The backend takes a module lease on each
//! open and a short-lived pin around callbacks. Removal withdraws the node
//! before shutting down the line discipline and releasing the driver context.

use alloc::{format, string::String, sync::Arc, vec::Vec};
use core::ffi::c_void;

use crate::{
    fs::{
        Error as FsError, Result as FsResult,
        devfs::{self, DevNodeId, DeviceNodeKind},
    },
    sys::{event::Event, sync::Mutex},
};

use super::tty::{ConsoleBackend, SerialSettings, Tty};
use crate::device::{
    error::{self, Error, Result},
    module::{self, Module},
};

/// Console behaviour flags.
pub mod flags {
    /// Reset terminal settings when the last file description closes.
    pub const RESET_ON_LAST_CLOSE: u64 = 1 << 0;
}

/// Byte-level operations a console backend implements.
#[repr(C)]
pub struct ConsoleOps {
    /// Size of this table, allowing later revisions to append entries.
    pub size: u32,
    /// Behaviour flags drawn from [`flags`].
    pub flags: u64,
    /// Context passed to every callback.
    pub context: *mut c_void,
    /// Prepares the backend for a new file description.
    pub open: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
    /// Releases a file description.
    pub close: Option<unsafe extern "C" fn(*mut c_void)>,
    /// Returns one immediately available byte, or a negative status.
    pub try_read: Option<unsafe extern "C" fn(*mut c_void, *mut u8) -> i32>,
    /// Reads available bytes in bulk. Negative results are status codes.
    pub read: Option<unsafe extern "C" fn(*mut c_void, *mut u8, usize) -> i64>,
    /// Writes bytes, honouring the non-blocking request.
    pub write: Option<unsafe extern "C" fn(*mut c_void, *const u8, usize, u8) -> i32>,
    /// Applies serial framing settings.
    pub configure: Option<unsafe extern "C" fn(*mut c_void, *const SerialFraming) -> i32>,
    /// Waits for queued output to reach the hardware.
    pub flush: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
    /// Discards queued input.
    pub flush_input: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
    /// Discards queued output.
    pub flush_output: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
    /// Generates a break condition for the requested duration.
    pub send_break: Option<unsafe extern "C" fn(*mut c_void, u64) -> i32>,
    /// Returns whether one byte can be written without waiting.
    pub writable: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
    /// Returns whether the endpoint has disconnected.
    pub hung_up: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
    /// Returns the number of bytes still queued for output.
    pub queued_output: Option<unsafe extern "C" fn(*mut c_void) -> i64>,
    /// Releases backend state when the terminal is removed.
    pub destroy: Option<unsafe extern "C" fn(*mut c_void)>,
    /// Event signalled while input is available.
    pub readable_event: usize,
    /// Event signalled while output space is available.
    pub writable_event: usize,
    /// Event signalled after the endpoint disconnects.
    pub hangup_event: usize,
}

/// Serial framing parameters handed to a backend.
#[repr(C)]
pub struct SerialFraming {
    /// Line rate in bits per second.
    pub baud: u32,
    /// Data bits per character.
    pub data_bits: u8,
    /// Stop bits per character.
    pub stop_bits: u8,
    /// Whether parity generation is enabled.
    pub parity: u8,
    /// Whether parity is odd rather than even.
    pub odd_parity: u8,
}

/// Adapts a driver console table to the shared terminal backend interface.
struct Backend {
    /// Validated C callback table copied at registration.
    ops: ConsoleOps,
    /// Module that owns the callbacks and their context.
    owner: Option<Arc<Module>>,
    /// Resolved input, output, and hangup events in ABI order.
    events: [Option<Arc<Event>>; 3],
}

// SAFETY: the operation table and context belong to the owning module, which
// cannot unload until the terminal is removed.
unsafe impl Send for Backend {}
// SAFETY: the ABI requires console operations to tolerate concurrent use by the
// line discipline's reader and writer paths.
unsafe impl Sync for Backend {}

impl Backend {
    /// Pins the owner while an ordinary console callback runs.
    fn pin(&self) -> FsResult<module::ModuleGuard> {
        module::pin_owner(self.owner.as_ref(), false).map_err(|_| FsError::Io)
    }
}

impl ConsoleBackend for Backend {
    /// Opens the driver endpoint and takes a module lease for the file description.
    fn open(&self, _flags: crate::fs::OpenFlags) -> FsResult<()> {
        // Keep the module's resources alive through the entire open, including
        // final line-discipline flushes and the matching backend close.
        if let Some(owner) = &self.owner {
            owner.begin_lease().map_err(FsError::from)?;
        }

        let result = if let Some(callback) = self.ops.open {
            // SAFETY: the open lease retains the module's resources.
            error::from_status(unsafe { callback(self.ops.context) }).map_err(FsError::from)
        } else {
            Ok(())
        };

        if result.is_err()
            && let Some(owner) = &self.owner
        {
            owner.end_lease();
        }
        result
    }

    /// Closes the driver endpoint and releases the file description's module lease.
    fn close(&self) {
        if let Some(callback) = self.ops.close {
            // SAFETY: the matching open's lease remains held through close.
            unsafe { callback(self.ops.context) };
        }

        if let Some(owner) = &self.owner {
            owner.end_lease();
        }
    }

    /// Returns a single byte when the backend supplies one immediately.
    fn try_read(&self) -> Option<u8> {
        let callback = self.ops.try_read?;
        let _pin = self.pin().ok()?;
        let mut byte = 0u8;
        // SAFETY: registration validated the callback and the output pointer
        // addresses local storage that outlives the call.
        let status = unsafe { callback(self.ops.context, &raw mut byte) };
        (status > 0).then_some(byte)
    }

    /// Uses the bulk input callback when provided and otherwise reads a byte at a time.
    fn read(&self, output: &mut [u8]) -> FsResult<usize> {
        let Some(callback) = self.ops.read else {
            return self.read_fallback(output);
        };
        let _pin = self.pin()?;
        // SAFETY: registration validated the callback, and the buffer describes
        // memory owned by the caller for this call.
        let value = unsafe { callback(self.ops.context, output.as_mut_ptr(), output.len()) };
        if value < 0 {
            return Err(Error::from_status(value as i32).into());
        }
        let read = value as usize;
        if read > output.len() {
            return Err(FsError::Io);
        }
        Ok(read)
    }

    /// Dispatches a complete byte slice and forwards the nonblocking request.
    fn write(&self, bytes: &[u8], nonblocking: bool) -> FsResult<()> {
        let callback = self.ops.write.ok_or(FsError::Unsupported)?;
        let _pin = self.pin()?;
        // SAFETY: registration validated the callback, and the buffer describes
        // memory owned by the caller for this call.
        let status = unsafe {
            callback(
                self.ops.context,
                bytes.as_ptr(),
                bytes.len(),
                u8::from(nonblocking),
            )
        };
        error::from_status(status).map_err(FsError::from)
    }

    /// Translates line discipline settings into the C serial framing ABI.
    fn configure(&self, settings: SerialSettings) -> FsResult<()> {
        let Some(callback) = self.ops.configure else {
            return Ok(());
        };
        let _pin = self.pin()?;
        let framing = SerialFraming {
            baud: settings.baud,
            data_bits: settings.data_bits,
            stop_bits: settings.stop_bits,
            parity: u8::from(settings.parity),
            odd_parity: u8::from(settings.odd_parity),
        };
        // SAFETY: registration validated the callback and `framing` outlives
        // the call.
        error::from_status(unsafe { callback(self.ops.context, &raw const framing) })
            .map_err(FsError::from)
    }

    /// Waits for the backend to transmit queued bytes.
    fn flush(&self) -> FsResult<()> {
        self.simple(self.ops.flush)
    }

    /// Uses the driver's input flush or drains available bytes through the default backend path.
    fn flush_input(&self) -> FsResult<()> {
        match self.ops.flush_input {
            Some(callback) => self.simple(Some(callback)),
            None => {
                let mut bytes = [0u8; 512];
                while self.read(&mut bytes)? != 0 {}
                Ok(())
            }
        }
    }

    /// Requests the driver to discard pending output when supported.
    fn flush_output(&self) -> FsResult<()> {
        self.simple(self.ops.flush_output)
    }

    /// Asks the driver to transmit a serial break for the requested duration.
    fn send_break(&self, duration: u64) -> FsResult<()> {
        let Some(callback) = self.ops.send_break else {
            return Ok(());
        };
        let _pin = self.pin()?;
        // SAFETY: registration validated the callback.
        error::from_status(unsafe { callback(self.ops.context, duration) }).map_err(FsError::from)
    }

    /// Reports that the console backend has disconnected.
    fn hung_up(&self) -> bool {
        self.predicate(self.ops.hung_up, false)
    }

    /// Reports when the backend can accept another output byte.
    fn writable(&self) -> bool {
        self.predicate(self.ops.writable, true)
    }

    /// Returns bytes still awaiting transmission when the backend can report them.
    fn queued_output(&self) -> usize {
        let Some(callback) = self.ops.queued_output else {
            return 0;
        };
        let Ok(_pin) = self.pin() else {
            return 0;
        };
        // SAFETY: registration validated the callback.
        let value = unsafe { callback(self.ops.context) };
        if value < 0 { 0 } else { value as usize }
    }

    /// Returns the resolved event for newly available input.
    fn readable_event(&self) -> Option<&Event> {
        self.events[0].as_deref()
    }

    /// Returns the resolved event for additional output capacity.
    fn writable_event(&self) -> Option<&Event> {
        self.events[1].as_deref()
    }

    /// Returns the resolved event for endpoint disconnection.
    fn hangup_event(&self) -> Option<&Event> {
        self.events[2].as_deref()
    }

    /// Reports whether the driver requested TTY reset after the final close.
    fn reset_on_last_close(&self) -> bool {
        self.ops.flags & flags::RESET_ON_LAST_CLOSE != 0
    }
}

impl Backend {
    /// Invokes an optional status-only callback with its module pinned.
    fn simple(&self, callback: Option<unsafe extern "C" fn(*mut c_void) -> i32>) -> FsResult<()> {
        let Some(callback) = callback else {
            return Ok(());
        };
        let _pin = self.pin()?;
        // SAFETY: registration validated the callback.
        error::from_status(unsafe { callback(self.ops.context) }).map_err(FsError::from)
    }

    /// Uses the supplied default when the predicate or its module is unavailable.
    fn predicate(
        &self,
        callback: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
        default: bool,
    ) -> bool {
        let Some(callback) = callback else {
            return default;
        };
        let Ok(_pin) = self.pin() else {
            return default;
        };
        // SAFETY: registration validated the callback.
        unsafe { callback(self.ops.context) > 0 }
    }
}

impl Drop for Backend {
    /// Destroys backend state with a teardown pin once its last reference drops.
    fn drop(&mut self) {
        let Some(callback) = self.ops.destroy else {
            return;
        };
        let Ok(_pin) = module::pin_owner(self.owner.as_ref(), true) else {
            return;
        };
        // SAFETY: registration validated the callback and no further console
        // operation can start once the backend is being dropped.
        unsafe { callback(self.ops.context) };
    }
}

/// A registered terminal.
pub struct Terminal {
    /// Line discipline retained until the terminal is withdrawn.
    tty: Arc<Tty>,
    /// Devfs node removed before the line discipline is shut down.
    node: DevNodeId,
    /// Module that registered the terminal, if any.
    owner: Option<Arc<Module>>,
}

/// Registry retaining published terminals until explicit removal or module teardown.
static TERMINALS: Mutex<Vec<Arc<Terminal>>> = Mutex::new(Vec::new());

/// Registers a terminal backed by a driver's console operations.
///
/// # Safety
///
/// Every callback in `ops` must follow the console ABI and stay executable
/// until the terminal is removed.
pub unsafe fn register(
    owner: Option<&Arc<Module>>,
    parent: DevNodeId,
    name: &str,
    mode: u16,
    baud: u32,
    ops: ConsoleOps,
) -> Result<Arc<Terminal>> {
    if (ops.size as usize) < size_of::<ConsoleOps>() {
        return Err(Error::InvalidArgument);
    }
    if name.is_empty() {
        return Err(Error::InvalidArgument);
    }

    let devfs = devfs::global()?;
    let path = terminal_path(parent, devfs.root_id(), name);
    let events = [ops.readable_event, ops.writable_event, ops.hangup_event]
        .map(crate::device::abi::events::resolve);
    let backend = Arc::new(Backend {
        events,
        ops,
        owner: owner.cloned(),
    });
    let tty = Tty::new(backend, path.into_boxed_str(), baud)?;
    let node = devfs.create_device(
        module::devfs_owner(owner),
        parent,
        name.as_bytes(),
        DeviceNodeKind::Character,
        mode,
        tty.clone(),
    )?;

    let terminal = Arc::new(Terminal {
        tty,
        node,
        owner: owner.cloned(),
    });
    TERMINALS.lock().push(terminal.clone());
    Ok(terminal)
}

/// Builds the path reported by a terminal to its userspace clients.
fn terminal_path(parent: DevNodeId, root: DevNodeId, name: &str) -> String {
    if parent == root {
        return format!("/dev/{name}");
    }
    // The pseudo-terminal slave directory is the only nested terminal directory.
    format!("/dev/pts/{name}")
}

/// Removes a registered terminal.
pub fn unregister(terminal: &Arc<Terminal>) -> Result<()> {
    devfs::global()?.remove_node(module::devfs_owner(terminal.owner.as_ref()), terminal.node)?;
    terminal.tty.shutdown();
    TERMINALS
        .lock()
        .retain(|entry| !Arc::ptr_eq(entry, terminal));
    Ok(())
}

/// Withdraws the terminals still owned by a failed module.
pub(crate) fn remove_module_terminals(module: &Arc<Module>) -> Result<()> {
    let owned: Vec<Arc<Terminal>> = TERMINALS
        .lock()
        .iter()
        .filter(|terminal| {
            terminal
                .owner
                .as_ref()
                .is_some_and(|owner| Arc::ptr_eq(owner, module))
        })
        .cloned()
        .collect();
    for terminal in owned {
        unregister(&terminal)?;
    }
    Ok(())
}
