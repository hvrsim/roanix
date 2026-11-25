//! Kernel-owned `/dev/ptmx` and `/dev/pts/*` pseudo terminals.
//!
//! The master multiplexor reserves a slot before allocating its byte queues.
//! A fixed slave node takes new opens once the master unlocks it. The same
//! slot stays reserved until the master and all slave descriptions close.
//! Queue changes and readiness signals share the slot lock. A blocked endpoint
//! drops that lock before sleeping so its peer can transfer data or close.

use crate::sys::event::EventSource;

use alloc::{collections::VecDeque, string::ToString, sync::Arc, vec::Vec};

use crate::{
    fs::{
        Error, IoctlContext, OpenFlags, PollEvents, Result, Vnode,
        devfs::{self, DeviceNodeKind, DeviceNodeOps, OwnerId, read_windows, write_windows},
        vfs,
    },
    mem::{IoSink, IoSource},
    proc::{self, credentials::Credentials},
    sys::{event::Event, smp::IrqSpinLock, sync::Once},
};

use super::tty::{self, ConsoleBackend, SerialSettings, Tty};

/// Number of master slots and fixed slave nodes.
const SLOT_COUNT: usize = 64;
/// Capacity of each directional byte queue.
const RING_CAPACITY: usize = 64 * 1024;

/// Open state and directional queues protected by the slot lock.
struct SlotState {
    /// Whether a master owns this slot or is allocating its queues.
    reserved: bool,
    generation: u64,
    /// Whether the reserved master is ready for I/O.
    master_open: bool,
    /// Whether the slave has opened during this master's lifetime.
    slave_seen: bool,
    /// Number of live slave open descriptions.
    slave_opens: u32,
    /// Whether userspace must unlock the slave before it can open.
    locked: bool,
    /// Bytes written by the slave and awaiting a master read.
    to_master: VecDeque<u8>,
    /// Bytes written by the master and awaiting a slave read.
    to_slave: VecDeque<u8>,
}

impl SlotState {
    /// Creates the state of an unallocated slot.
    const fn new() -> Self {
        Self {
            reserved: false,
            generation: 0,
            master_open: false,
            slave_seen: false,
            slave_opens: 0,
            locked: true,
            to_master: VecDeque::new(),
            to_slave: VecDeque::new(),
        }
    }

    /// Returns whether the master still owns the reserved slot.
    fn active(&self) -> bool {
        self.reserved && self.master_open
    }

    /// Returns the slot to the pool once both endpoints are closed.
    fn cleanup(&mut self) {
        if self.reserved && !self.master_open && self.slave_opens == 0 {
            self.reserved = false;
            self.locked = true;
            self.to_master.clear();
            self.to_slave.clear();
        }
    }
}

/// Readiness and connection changes observed by the two endpoints.
struct SlotEvents {
    /// Signals changes in whether a slave is present.
    master_state: Event,
    /// Signals slave output or a peer state change to the master reader.
    master_readable: Event,
    /// Signals capacity for slave output bound for the master.
    master_writable: Event,
    /// Signals master input or master disconnect to the slave.
    slave_readable: Event,
    /// Signals capacity for master input bound for the slave.
    slave_writable: Event,
}

impl SlotEvents {
    /// Creates the event set for an unallocated slot.
    const fn new() -> Self {
        Self {
            master_state: Event::new(),
            master_readable: Event::new(),
            master_writable: Event::new(),
            slave_readable: Event::new(),
            slave_writable: Event::new(),
        }
    }

    /// Resets readiness before exposing a freshly opened master.
    fn reset_for_open(&self) {
        self.master_state.reset();
        self.master_readable.reset();
        self.slave_readable.reset();
        self.master_writable.signal();
        self.slave_writable.signal();
    }
}

/// One reusable master and slave pair and its synchronization.
struct PtySlot {
    /// Protects endpoint state and queues while readiness events are updated.
    state: IrqSpinLock<SlotState>,
    /// Wakeups shared by both endpoints and the terminal input worker.
    events: SlotEvents,
    slave: Once<Vnode>,
}

impl PtySlot {
    /// Creates an unallocated slot with an independent lock and event set.
    const fn new() -> Self {
        Self {
            state: IrqSpinLock::new(SlotState::new()),
            events: SlotEvents::new(),
            slave: Once::new(),
        }
    }
}

/// Pool shared by the master multiplexor and the fixed slave nodes.
static SLOTS: [PtySlot; SLOT_COUNT] = [const { PtySlot::new() }; SLOT_COUNT];

/// Decodes the one-based master file context into its slot.
fn slot_for_context(context: usize) -> Result<&'static PtySlot> {
    SLOTS
        .get(context.checked_sub(1).ok_or(Error::InvalidArgument)?)
        .ok_or(Error::InvalidArgument)
}

/// Reserves one full byte queue before acquiring the slot lock.
fn allocated_queue() -> Result<VecDeque<u8>> {
    let mut queue = VecDeque::new();
    queue
        .try_reserve_exact(RING_CAPACITY)
        .map_err(|_| Error::NoSpace)?;
    Ok(queue)
}

/// Removes up to the destination length from the front of the queue.
fn drain(queue: &mut VecDeque<u8>, output: &mut [u8]) -> usize {
    let count = output.len().min(queue.len());
    for byte in &mut output[..count] {
        *byte = queue.pop_front().expect("pty: counted queue byte vanished");
    }
    count
}

/// Appends only the bytes that fit within the configured queue limit.
fn append(queue: &mut VecDeque<u8>, input: &[u8]) -> usize {
    let count = input.len().min(RING_CAPACITY - queue.len());
    queue.extend(&input[..count]);
    count
}

/// Device operations for the `/dev/ptmx` multiplexor.
struct Master;

impl Master {
    /// Reads bytes from the slave, waiting for input or the first slave open.
    fn read(slot: &'static PtySlot, output: &mut [u8], nonblocking: bool) -> Result<usize> {
        loop {
            let wait = {
                let mut state = slot.state.lock();
                if !state.active() {
                    return Err(Error::Io);
                }

                if !state.to_master.is_empty() {
                    let count = drain(&mut state.to_master, output);
                    if state.to_master.is_empty() {
                        slot.events.master_readable.reset();
                    }
                    slot.events.master_writable.signal();
                    return Ok(count);
                }

                if state.slave_seen && state.slave_opens == 0 {
                    return Err(Error::Io);
                }
                if nonblocking {
                    return Err(Error::WouldBlock);
                }

                if state.slave_opens == 0 {
                    slot.events.master_state.reset();
                    &slot.events.master_state
                } else {
                    slot.events.master_readable.reset();
                    &slot.events.master_readable
                }
            };

            tty::wait_interruptibly(wait, None)?;
        }
    }

    /// Writes bytes to the slave, waiting for a peer or available queue space.
    fn write(slot: &'static PtySlot, input: &[u8], nonblocking: bool) -> Result<usize> {
        loop {
            let wait = {
                let mut state = slot.state.lock();
                if !state.active() {
                    return Err(Error::Io);
                }
                if state.slave_seen && state.slave_opens == 0 {
                    return Err(Error::Io);
                }

                if state.slave_opens == 0 {
                    if nonblocking {
                        return Err(Error::WouldBlock);
                    }
                    slot.events.master_state.reset();
                    &slot.events.master_state
                } else if state.to_slave.len() < RING_CAPACITY {
                    let count = append(&mut state.to_slave, input);
                    if state.to_slave.len() == RING_CAPACITY {
                        slot.events.slave_writable.reset();
                    }
                    slot.events.slave_readable.signal();
                    return Ok(count);
                } else {
                    if nonblocking {
                        return Err(Error::WouldBlock);
                    }
                    slot.events.slave_writable.reset();
                    &slot.events.slave_writable
                }
            };

            tty::wait_interruptibly(wait, None)?;
        }
    }
}

impl DeviceNodeOps for Master {
    /// Reserves a free slot and allocates its queues before exposing the master.
    fn open(&self, _flags: u32) -> Result<usize> {
        let credentials =
            proc::current().map_or(Credentials::ROOT, |process| process.credentials());
        for (index, slot) in SLOTS.iter().enumerate() {
            {
                let mut state = slot.state.lock();
                if state.reserved {
                    continue;
                }
                state.reserved = true;
            }

            let queues = match (allocated_queue(), allocated_queue()) {
                (Ok(to_master), Ok(to_slave)) => (to_master, to_slave),
                (Err(error), _) | (_, Err(error)) => {
                    slot.state.lock().reserved = false;
                    return Err(error);
                }
            };

            let slave = slot
                .slave
                .get()
                .expect("pty: master published before slaves");
            if let Err(error) = devfs::reset_pty_permissions(
                slave,
                credentials.users.effective,
                credentials.groups.effective,
            ) {
                slot.state.lock().reserved = false;
                return Err(error);
            }

            let mut state = slot.state.lock();
            state.generation = state.generation.wrapping_add(1);
            state.master_open = true;
            state.slave_seen = false;
            state.slave_opens = 0;
            state.locked = true;
            let old_master = core::mem::replace(&mut state.to_master, queues.0);
            let old_slave = core::mem::replace(&mut state.to_slave, queues.1);
            slot.events.reset_for_open();

            // Large buffers can use the VM allocator, which may sleep on free.
            drop(state);
            drop((old_master, old_slave));
            return Ok(index + 1);
        }
        Err(Error::NoSpace)
    }

    /// Disconnects the master and wakes the slave before checking whether the slot can be reused.
    fn close(&self, file_context: usize, _flags: u32) {
        let Ok(slot) = slot_for_context(file_context) else {
            return;
        };
        let mut state = slot.state.lock();
        if !state.active() {
            return;
        }

        state.master_open = false;
        slot.events.master_writable.signal();
        slot.events.slave_readable.signal();
        slot.events.slave_writable.signal();
        state.cleanup();
    }

    /// Transfers slave output into I/O windows using the file's blocking mode.
    fn read_at_with_flags(
        &self,
        file_context: usize,
        offset: u64,
        sink: &mut IoSink<'_>,
        flags: u32,
    ) -> Result<usize> {
        let slot = slot_for_context(file_context)?;
        read_windows(sink, offset, flags, |_, output, flags| {
            Master::read(
                slot,
                output,
                OpenFlags::from_bits_retain(flags).contains(OpenFlags::NONBLOCK),
            )
        })
    }

    /// Transfers input to the slave using bounded I/O windows.
    fn write_at_with_flags(
        &self,
        file_context: usize,
        offset: u64,
        source: &IoSource<'_>,
        flags: u32,
    ) -> Result<usize> {
        let slot = slot_for_context(file_context)?;
        write_windows(source, offset, flags, |_, input, flags| {
            Master::write(
                slot,
                input,
                OpenFlags::from_bits_retain(flags).contains(OpenFlags::NONBLOCK),
            )
        })
    }

    /// Reports available bytes, write capacity, and peer disconnect for the master.
    fn poll(
        &self,
        file_context: usize,
        _offset: u64,
        events: PollEvents,
        _flags: u32,
    ) -> Result<PollEvents> {
        let state = slot_for_context(file_context)?.state.lock();
        if !state.active() {
            return Ok(PollEvents::HUP);
        }

        let mut ready = PollEvents::empty();
        if !state.to_master.is_empty() {
            ready |= events & (PollEvents::IN | PollEvents::RDNORM);
        }
        if state.slave_seen && state.slave_opens == 0 {
            ready |= PollEvents::HUP;
        } else if state.slave_opens != 0 && state.to_slave.len() < RING_CAPACITY {
            ready |= events & (PollEvents::OUT | PollEvents::WRNORM);
        }
        Ok(ready)
    }

    /// Registers input, connection, and capacity notifications selected by the caller.
    fn poll_events<'a>(
        &'a self,
        file_context: usize,
        events: PollEvents,
        output: &mut Vec<EventSource<'a>>,
    ) -> bool {
        let Ok(slot) = slot_for_context(file_context) else {
            return false;
        };

        if events.intersects(PollEvents::IN | PollEvents::RDNORM | PollEvents::HUP) {
            output.push((&slot.events.master_readable).into());
            output.push((&slot.events.master_state).into());
        }
        if events.intersects(PollEvents::OUT | PollEvents::WRNORM) {
            output.push((&slot.events.slave_writable).into());
        }
        true
    }

    /// Handles the slave number, slave lock bit, and master input byte count.
    fn ioctl(
        &self,
        file_context: usize,
        _context: IoctlContext,
        request: u64,
        _value: u64,
        argument: &mut [u8],
    ) -> Result<u64> {
        let bytes: &mut [u8; 4] = argument.try_into().map_err(|_| Error::InvalidArgument)?;
        let slot = slot_for_context(file_context)?;

        match request {
            tty::TIOCGPTN => {
                *bytes = u32::try_from(file_context - 1)
                    .map_err(|_| Error::InvalidArgument)?
                    .to_ne_bytes();
            }
            tty::TIOCSPTLCK => {
                let mut state = slot.state.lock();
                if !state.active() {
                    return Err(Error::Io);
                }
                state.locked = i32::from_ne_bytes(*bytes) != 0;
            }
            tty::FIONREAD => {
                let count = i32::try_from(slot.state.lock().to_master.len()).unwrap_or(i32::MAX);
                *bytes = count.to_ne_bytes();
            }
            _ => return Err(Error::NotTty),
        }
        Ok(0)
    }
}

/// Byte transport backing the slave TTY for a single slot.
struct SlaveBackend {
    /// Pool slot that supplies this slave's I/O and connection state.
    slot: &'static PtySlot,
}

impl ConsoleBackend for SlaveBackend {
    /// Opens an unlocked slave and signals the master that its peer is available.
    fn open(&self, flags: OpenFlags) -> Result<()> {
        let generation = self.slot.state.lock().generation;
        let credentials =
            proc::current().map_or(Credentials::ROOT, |process| process.credentials());
        let slave = self.slot.slave.get().ok_or(Error::Io)?;
        let requested = if flags.contains(OpenFlags::READ) {
            vfs::READ
        } else {
            0
        } | if flags.contains(OpenFlags::WRITE) {
            vfs::WRITE
        } else {
            0
        };
        vfs::check_access(&credentials, slave, requested)?;
        let mut state = self.slot.state.lock();
        if !state.active() || state.locked || state.generation != generation {
            return Err(Error::Io);
        }

        state.slave_seen = true;
        state.slave_opens = state.slave_opens.checked_add(1).ok_or(Error::Busy)?;
        self.slot.events.master_state.signal();
        Ok(())
    }

    /// Releases one slave open and discards unread master input when the last slave closes.
    fn close(&self) {
        let mut state = self.slot.state.lock();
        if !state.reserved || state.slave_opens == 0 {
            return;
        }

        state.slave_opens -= 1;
        if state.slave_opens == 0 {
            state.to_slave.clear();
            self.slot.events.slave_readable.reset();
        }
        self.slot.events.master_state.signal();
        self.slot.events.master_readable.signal();
        self.slot.events.slave_writable.signal();
        state.cleanup();
    }

    /// Consumes one master byte and wakes writers waiting for queue space.
    fn try_read(&self) -> Option<u8> {
        let mut state = self.slot.state.lock();
        let byte = state.to_slave.pop_front()?;
        if state.to_slave.is_empty() {
            self.slot.events.slave_readable.reset();
        }
        self.slot.events.slave_writable.signal();
        Some(byte)
    }

    /// Copies queued master input into the slave line discipline without waiting.
    fn read(&self, output: &mut [u8]) -> Result<usize> {
        let mut state = self.slot.state.lock();
        let count = drain(&mut state.to_slave, output);
        if state.to_slave.is_empty() {
            self.slot.events.slave_readable.reset();
        }
        self.slot.events.slave_writable.signal();
        Ok(count)
    }

    /// Sends a complete slave output batch to the master or returns an error without queuing it.
    fn write(&self, bytes: &[u8], nonblocking: bool) -> Result<()> {
        if bytes.is_empty() {
            return Ok(());
        }
        if bytes.len() > RING_CAPACITY {
            return Err(Error::InvalidArgument);
        }
        loop {
            let wait = {
                let mut state = self.slot.state.lock();
                if !state.active() {
                    return Err(Error::Io);
                }
                // ConsoleBackend promises all-or-nothing writes. Only enqueue
                // a whole TTY batch so an interrupted wait leaves no bytes behind.
                if RING_CAPACITY - state.to_master.len() >= bytes.len() {
                    append(&mut state.to_master, bytes);
                    if state.to_master.len() == RING_CAPACITY {
                        self.slot.events.master_writable.reset();
                    }
                    self.slot.events.master_readable.signal();
                    return Ok(());
                }
                if nonblocking {
                    return Err(Error::WouldBlock);
                }
                self.slot.events.master_writable.reset();
                &self.slot.events.master_writable
            };
            tty::wait_interruptibly(wait, None)?;
        }
    }

    /// Accepts serial framing settings for a peer that exchanges bytes in software.
    fn configure(&self, _settings: SerialSettings) -> Result<()> {
        Ok(())
    }

    /// Discards queued master bytes and makes room for master writes.
    fn flush_input(&self) -> Result<()> {
        let mut state = self.slot.state.lock();
        state.to_slave.clear();
        self.slot.events.slave_readable.reset();
        self.slot.events.slave_writable.signal();
        Ok(())
    }

    /// Discards queued slave output and wakes the slave writer.
    fn flush_output(&self) -> Result<()> {
        let mut state = self.slot.state.lock();
        state.to_master.clear();
        self.slot.events.master_readable.reset();
        self.slot.events.master_writable.signal();
        Ok(())
    }

    /// Reports that the master is no longer connected.
    fn hung_up(&self) -> bool {
        !self.slot.state.lock().active()
    }

    /// Reports whether the master-bound queue has room for another byte.
    fn writable(&self) -> bool {
        self.slot.state.lock().to_master.len() < RING_CAPACITY
    }

    /// Returns the bytes still waiting for the master to read.
    fn queued_output(&self) -> usize {
        self.slot.state.lock().to_master.len()
    }

    /// Returns the event that wakes the slave reader.
    fn readable_event(&self) -> Option<&Event> {
        Some(&self.slot.events.slave_readable)
    }

    /// Returns the event that wakes writers when the master consumes output.
    fn writable_event(&self) -> Option<&Event> {
        Some(&self.slot.events.master_writable)
    }

    /// Uses the slave reader's event to notify it of master disconnect.
    fn hangup_event(&self) -> Option<&Event> {
        Some(&self.slot.events.slave_readable)
    }

    /// Requests a fresh TTY configuration after the final slave close.
    fn reset_on_last_close(&self) -> bool {
        true
    }
}

/// Publishes the multiplexor and its fixed slave namespace.
pub(super) fn init() -> crate::device::Result<()> {
    let devfs = devfs::global()?;
    let root = devfs.root_id();
    let pts = devfs.create_dir(OwnerId::KERNEL, root, b"pts", 0o755)?;

    for (index, slot) in SLOTS.iter().enumerate() {
        let name = index.to_string();
        let tty = Tty::new(
            Arc::new(SlaveBackend { slot }),
            alloc::format!("/dev/pts/{name}").into_boxed_str(),
            38_400,
        )?;
        let slave = devfs.create_device(
            OwnerId::KERNEL,
            pts,
            name.as_bytes(),
            DeviceNodeKind::Character,
            0o620,
            tty,
        )?;
        let slave = devfs.vnode(slave)?;
        slot.slave.call_once(|| slave);
    }

    devfs.create_device(
        OwnerId::KERNEL,
        root,
        b"ptmx",
        DeviceNodeKind::Character,
        0o666,
        Arc::new(Master),
    )?;
    Ok(())
}
