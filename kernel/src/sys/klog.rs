//! Kernel logging and the /dev/kmsg text device.
//!
//! Producers format without allocating, then append to a bounded byte ring.
//! The ring lock protects only byte copies and positions. Console I/O and
//! userspace copies run after releasing it. Each readable open starts at the
//! oldest retained line and follows new messages with its own cursor.

use alloc::{boxed::Box, sync::Arc, vec::Vec};
use core::{
    fmt::{self, Write},
    sync::atomic::{
        AtomicBool, AtomicU8,
        Ordering::{Acquire, Relaxed, Release},
    },
};

use crate::{
    arch,
    fs::{
        Error, OpenFlags, PollEvents, Result,
        devfs::{self, DeviceNodeKind, DeviceNodeOps, OwnerId},
    },
    mem::{IoSink, IoSource},
    sys::{
        event::{Event, EventListener, EventSource},
        smp::IrqSpinLock,
        sync::Mutex,
    },
};

/// Driver ABI severity, ordered from most to least urgent.
#[repr(u8)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Level {
    /// A fatal condition.
    Emergency = 0,
    /// An operation failed.
    Error = 1,
    /// An unexpected but recoverable condition.
    Warn = 2,
    /// A normal operational message.
    Info = 3,
    /// Diagnostic detail.
    Debug = 4,
    /// High-frequency diagnostic detail.
    Trace = 5,
}

impl Level {
    /// Decodes a driver ABI value, saturating at trace.
    pub(crate) const fn from_raw(value: u8) -> Self {
        match value {
            0 => Self::Emergency,
            1 => Self::Error,
            2 => Self::Warn,
            3 => Self::Info,
            4 => Self::Debug,
            _ => Self::Trace,
        }
    }

    /// Returns the driver ABI value.
    pub(crate) const fn as_raw(self) -> u8 {
        self as u8
    }

    /// Returns the severity glyph and its console SGR parameters.
    fn style(self) -> (char, &'static str) {
        match self {
            Self::Emergency => ('X', "1;41;97"),
            Self::Error => ('E', "1;31"),
            Self::Warn => ('!', "1;33"),
            Self::Info => ('*', "1;32"),
            Self::Debug => ('D', "1;34"),
            Self::Trace => ('T', "0;35"),
        }
    }
}

impl From<log::Level> for Level {
    /// Translates the Rust facade's severity into the driver ABI ordering.
    fn from(level: log::Level) -> Self {
        match level {
            log::Level::Error => Self::Error,
            log::Level::Warn => Self::Warn,
            log::Level::Info => Self::Info,
            log::Level::Debug => Self::Debug,
            log::Level::Trace => Self::Trace,
        }
    }
}

static RING: IrqSpinLock<Ring> = IrqSpinLock::new(Ring::new());
static ARRIVAL: Event = Event::new();
static CONSOLE: IrqSpinLock<()> = IrqSpinLock::new(());
static CONSOLE_READY: AtomicBool = AtomicBool::new(false);
static PANICKING: AtomicBool = AtomicBool::new(false);
static LEVELS: AtomicU8 = AtomicU8::new(pack_levels(Level::Info, Level::Info));

/// Packs both thresholds so the driver API can change them atomically.
const fn pack_levels(record: Level, console: Level) -> u8 {
    (record.as_raw() << 4) | console.as_raw()
}

/// Returns the least urgent severity retained in the ring.
pub(crate) fn record_level() -> Level {
    Level::from_raw(LEVELS.load(Relaxed) >> 4)
}

/// Returns the least urgent severity mirrored to the console.
pub(crate) fn console_level() -> Level {
    Level::from_raw(LEVELS.load(Relaxed) & 0xf)
}

/// Changes the retention threshold, clamps the console threshold, and returns
/// the previous retention threshold.
pub(crate) fn set_record_level(level: Level) -> Level {
    let previous = LEVELS
        .try_update(Relaxed, Relaxed, |current| {
            let console = Level::from_raw(current & 0xf).min(level);
            Some(pack_levels(level, console))
        })
        .unwrap();
    Level::from_raw(previous >> 4)
}

/// Changes the console threshold, widens retention if needed, and returns
/// the previous console threshold.
pub(crate) fn set_console_level(level: Level) -> Level {
    let previous = LEVELS
        .try_update(Relaxed, Relaxed, |current| {
            let record = Level::from_raw(current >> 4).max(level);
            Some(pack_levels(record, level))
        })
        .unwrap();
    Level::from_raw(previous & 0xf)
}

/// Connects Rust's log facade to the kernel log.
pub(crate) fn init() {
    log::set_logger(&Logger).expect("kernel logger already installed");
    log::set_max_level(log::LevelFilter::Trace);
}

/// Enables mirroring after the architecture initializes its console.
pub(crate) fn enable_console() {
    CONSOLE_READY.store(true, Release);
}

/// Routes Rust log macros through the same writer as driver messages.
struct Logger;

impl log::Log for Logger {
    /// Applies the current retention threshold.
    fn enabled(&self, metadata: &log::Metadata<'_>) -> bool {
        Level::from(metadata.level()) <= record_level()
    }

    /// Logs the final component of the Rust target with its source location.
    fn log(&self, record: &log::Record<'_>) {
        let location = record.file().map(|file| (file, record.line().unwrap_or(0)));
        let target = record.target();
        let tag = target.rsplit_once("::").map_or(target, |(_, name)| name);
        write_message(record.level().into(), tag, location, *record.args());
    }

    /// Messages are published synchronously.
    fn flush(&self) {}
}

/// Emits a driver or userspace message tagged by its origin.
pub(crate) fn emit(level: Level, target: &str, args: fmt::Arguments<'_>) {
    write_message(level, target, None, args);
}

/// Formats one message and publishes it to the ring before any console I/O.
fn write_message(
    level: Level,
    target: &str,
    location: Option<(&str, u32)>,
    args: fmt::Arguments<'_>,
) {
    if level > record_level() || PANICKING.load(Acquire) {
        return;
    }

    let mut line = Line::new();
    let (glyph, color) = level.style();
    let _ = write!(line, "[{glyph}] ");
    let source_start = line.len;
    let source = location.map_or(Ok(()), |(file, number)| {
        let file = file.strip_prefix("kernel/").unwrap_or(file);
        write!(line, "({file}:{number})")
    });
    let source_end = line.len;
    let result = source.and_then(|()| {
        if location.is_some() {
            line.write_char(' ')?;
        }
        if !target.is_empty() {
            line.write_str(target)?;
            line.write_str(": ")?;
        }
        line.write_fmt(args)
    });
    let text = line.finish(result);

    RING.lock().append(text);
    ARRIVAL.wake_all();
    if level <= console_level() && CONSOLE_READY.load(Acquire) {
        write_console(
            glyph,
            color,
            &text[source_start..source_end],
            &text[source_end..],
        );
    }
}

/// Adds the original console colors to the formatted line, then writes it as
/// a unit. The glyph and optional source location precede the message body.
fn write_console(glyph: char, color: &str, source: &[u8], body: &[u8]) {
    let (dim, reset): (&[u8], &[u8]) = if source.is_empty() {
        (b"", b"")
    } else {
        (b"\x1b[2m", b"\x1b[0m")
    };
    let mut colored = [0; LINE_CAPACITY + 32];
    let mut glyph_bytes = [0; 4];
    let mut len = 0;
    for part in [
        b"[\x1b[".as_slice(),
        color.as_bytes(),
        b"m",
        glyph.encode_utf8(&mut glyph_bytes).as_bytes(),
        b"\x1b[0m] ",
        dim,
        source,
        reset,
        body,
    ] {
        colored[len..len + part.len()].copy_from_slice(part);
        len += part.len();
    }

    let _console = CONSOLE.lock();
    if !PANICKING.load(Acquire) {
        arch::console_write(&colored[..len]);
    }
}

/// Suppresses ordinary console output before the panic CPU stops its peers.
pub(crate) fn enter_panic_mode() {
    PANICKING.store(true, Release);
}

/// Writes panic output directly. A CPU stopped during panic may own either
/// lock, so console output bypasses its lock and history uses a try-lock.
pub(crate) fn emergency(args: fmt::Arguments<'_>) {
    let mut line = Line::new();
    let result = line.write_fmt(args);
    let text = line.finish(result);
    if CONSOLE_READY.load(Acquire) {
        arch::console_write(text);
    }
    if let Some(mut ring) = RING.try_lock() {
        ring.append(text);
    }
}

const LINE_CAPACITY: usize = 512;
const RING_CAPACITY: usize = 128 * 1024;
const IO_CHUNK: usize = 4096;

/// A bounded UTF-8 formatter with room for an ellipsis and final newline.
struct Line {
    bytes: [u8; LINE_CAPACITY],
    len: usize,
}

impl Line {
    /// Creates an empty line on the stack.
    fn new() -> Self {
        Self {
            bytes: [0; LINE_CAPACITY],
            len: 0,
        }
    }

    /// Finalizes a line and marks truncation when formatting filled the buffer.
    fn finish(&mut self, result: fmt::Result) -> &[u8] {
        if result.is_err() {
            self.bytes[self.len..self.len + 3].copy_from_slice(b"...");
            self.len += 3;
        } else if self.bytes[..self.len].last() == Some(&b'\n') {
            return &self.bytes[..self.len];
        }
        self.bytes[self.len] = b'\n';
        &self.bytes[..self.len + 1]
    }
}

impl Write for Line {
    /// Copies the UTF-8 prefix that fits, preserving character boundaries.
    fn write_str(&mut self, text: &str) -> fmt::Result {
        let limit = (self.bytes.len() - 4 - self.len).min(text.len());
        let count = text.floor_char_boundary(limit);
        self.bytes[self.len..self.len + count].copy_from_slice(&text.as_bytes()[..count]);
        self.len += count;
        if count == text.len() {
            Ok(())
        } else {
            Err(fmt::Error)
        }
    }
}

/// Circular text storage addressed by absolute byte offsets.
struct Ring {
    bytes: [u8; RING_CAPACITY],
    start: u64,
    end: u64,
}

impl Ring {
    /// Creates empty history suitable for static initialization.
    const fn new() -> Self {
        Self {
            bytes: [0; RING_CAPACITY],
            start: 0,
            end: 0,
        }
    }

    /// Appends a formatted line, evicting through newlines to make room.
    fn append(&mut self, line: &[u8]) {
        debug_assert!(line.len() <= LINE_CAPACITY && line.last() == Some(&b'\n'));
        let end = self.end + line.len() as u64;
        while end - self.start > RING_CAPACITY as u64 {
            while self.bytes[Self::index(self.start)] != b'\n' {
                self.start += 1;
            }
            self.start += 1;
        }

        let index = Self::index(self.end);
        let first = line.len().min(RING_CAPACITY - index);
        self.bytes[index..index + first].copy_from_slice(&line[..first]);
        self.bytes[..line.len() - first].copy_from_slice(&line[first..]);
        self.end = end;
    }

    /// Copies available bytes, skipping any history evicted before this read.
    /// Returns the starting byte offset and length of the copy.
    fn read(&self, cursor: u64, output: &mut [u8]) -> (u64, usize) {
        let cursor = cursor.max(self.start);
        let count = output.len().min((self.end - cursor) as usize);
        let index = Self::index(cursor);
        let first = count.min(RING_CAPACITY - index);
        output[..first].copy_from_slice(&self.bytes[index..index + first]);
        output[first..count].copy_from_slice(&self.bytes[..count - first]);
        (cursor, count)
    }

    /// Converts an absolute byte offset to a position in the backing array.
    fn index(position: u64) -> usize {
        position as usize % RING_CAPACITY
    }
}

/// State shared by descriptors that refer to the same open file description.
/// Read and write operations serialize independently.
struct OpenLog {
    cursor: Option<Mutex<u64>>,
    input: Mutex<PendingLine>,
}

/// Native implementation of the non-seekable /dev/kmsg character device.
struct Kmsg;

impl Kmsg {
    /// Borrows the state for a live open.
    ///
    /// # Safety
    ///
    /// A nonzero context must belong to a live open on this device.
    unsafe fn open_log(&self, context: usize) -> Result<&OpenLog> {
        if context == 0 {
            return Err(Error::BadFileDescriptor);
        }
        // SAFETY: the VFS keeps the allocation live while this open is in use.
        Ok(unsafe { &*(context as *const OpenLog) })
    }
}

impl DeviceNodeOps for Kmsg {
    /// Creates a line buffer and starts readable opens at the oldest line.
    fn open(&self, flags: u32) -> Result<usize> {
        let cursor = (flags & OpenFlags::READ.bits() != 0).then(|| Mutex::new(RING.lock().start));
        let open = Box::try_new(OpenLog {
            cursor,
            input: Mutex::new(PendingLine::new()),
        })
        .map_err(|_| Error::OutOfMemory)?;
        Ok(Box::into_raw(open) as usize)
    }

    /// Publishes any final fragment when the last reference to the open closes.
    fn close(&self, context: usize, _flags: u32) {
        if context != 0 {
            // SAFETY: the VFS closes each successful open exactly once.
            let mut open = unsafe { Box::from_raw(context as *mut OpenLog) };
            open.input.get_mut().flush();
        }
    }

    /// Reads available bytes, waiting at the end unless opened with O_NONBLOCK.
    fn read_at_with_flags(
        &self,
        context: usize,
        _offset: u64,
        sink: &mut IoSink<'_>,
        flags: u32,
    ) -> Result<usize> {
        // SAFETY: devfs supplies the live open context, or zero for a bare vnode.
        let open = unsafe { self.open_log(context) }?;
        let cursor = open.cursor.as_ref().ok_or(Error::BadFileDescriptor)?;
        if sink.is_empty() {
            return Ok(0);
        }

        let mut bytes = [0; IO_CHUNK];
        let capacity = bytes.len().min(sink.len());
        loop {
            let arrival = ARRIVAL.listen();
            {
                let mut cursor = cursor.lock();
                let (start, count) = RING.lock().read(*cursor, &mut bytes[..capacity]);
                if count != 0 {
                    sink.store(0, &bytes[..count])
                        .map_err(|_| Error::InvalidArgument)?;
                    *cursor = start + count as u64;
                    return Ok(count);
                }
            }

            if flags & OpenFlags::NONBLOCK.bits() != 0 {
                return Err(Error::WouldBlock);
            }
            wait_for_arrival(arrival)?;
        }
    }

    /// Accepts up to one I/O chunk and publishes complete lines from this open.
    fn write_at_with_flags(
        &self,
        context: usize,
        _offset: u64,
        source: &IoSource<'_>,
        _flags: u32,
    ) -> Result<usize> {
        // SAFETY: devfs supplies the live open context, or zero for a bare vnode.
        let open = unsafe { self.open_log(context) }?;
        let mut bytes = [0; IO_CHUNK];
        let count = bytes.len().min(source.len());
        source
            .load(0, &mut bytes[..count])
            .map_err(|_| Error::InvalidArgument)?;
        open.input.lock().push(&bytes[..count]);
        Ok(count)
    }

    /// Reports input ready when this open has unread bytes.
    fn poll(
        &self,
        context: usize,
        _offset: u64,
        events: PollEvents,
        flags: u32,
    ) -> Result<PollEvents> {
        let flags = OpenFlags::from_bits_retain(flags);
        let mut ready = PollEvents::empty();
        let input = events & (PollEvents::IN | PollEvents::RDNORM);
        if flags.contains(OpenFlags::READ) && !input.is_empty() {
            // SAFETY: devfs supplies the live open context.
            let open = unsafe { self.open_log(context) }?;
            let cursor = *open.cursor.as_ref().ok_or(Error::BadFileDescriptor)?.lock();
            if cursor < RING.lock().end {
                ready |= input;
            }
        }
        if flags.contains(OpenFlags::WRITE) {
            ready |= PollEvents::OUT | PollEvents::WRNORM;
        }
        Ok(events & ready)
    }

    /// Subscribes read polling to newly appended messages.
    fn poll_events<'a>(
        &'a self,
        _context: usize,
        events: PollEvents,
        output: &mut Vec<EventSource<'a>>,
    ) -> bool {
        if events.intersects(PollEvents::IN | PollEvents::RDNORM) {
            output.push((&ARRIVAL).into());
        }
        true
    }
}

/// Waits on the notification captured before checking the ring, or returns
/// promptly when the calling process receives a signal.
fn wait_for_arrival(arrival: EventListener<'_>) -> Result<()> {
    if let Some(process) = crate::proc::current() {
        let interrupt = process.interrupt_event().listen();
        if process.is_exited()
            || process.prepare_interrupt_wait()
            || EventListener::wait_any(&[arrival, interrupt]) == 1
        {
            return Err(Error::Interrupted);
        }
    } else {
        arrival.wait();
    }
    Ok(())
}

/// Publishes the root-only kernel log device after devfs is mounted.
pub(crate) fn register_device() -> Result<()> {
    let devfs = devfs::global()?;
    devfs.create_device(
        OwnerId::KERNEL,
        devfs.root_id(),
        b"kmsg",
        DeviceNodeKind::Character,
        0o600,
        Arc::new(Kmsg),
    )?;
    Ok(())
}

/// Raw bytes of one unfinished userspace line. Once full, further bytes are
/// discarded through the next newline. The normal formatter marks truncation.
struct PendingLine {
    bytes: [u8; LINE_CAPACITY],
    len: usize,
}

impl PendingLine {
    /// Creates an empty line buffer for a new open.
    fn new() -> Self {
        Self {
            bytes: [0; LINE_CAPACITY],
            len: 0,
        }
    }

    /// Joins fragments from successive writes and emits each completed line.
    fn push(&mut self, input: &[u8]) {
        for fragment in input.split_inclusive(|&byte| byte == b'\n') {
            let complete = fragment.last() == Some(&b'\n');
            let text_len = fragment.len() - usize::from(complete);
            let count = text_len.min(self.bytes.len() - self.len);
            self.bytes[self.len..self.len + count].copy_from_slice(&fragment[..count]);
            self.len += count;
            if complete {
                self.flush();
            }
        }
    }

    /// Publishes the buffered line with its optional syslog priority.
    fn flush(&mut self) {
        let (level, message) = split_priority(&self.bytes[..self.len]);
        if !message.is_empty() {
            emit(level, "", format_args!("{}", UserLine(message)));
        }
        self.len = 0;
    }
}

/// Parses an optional syslog priority prefix used by service managers.
fn split_priority(bytes: &[u8]) -> (Level, &[u8]) {
    if let Some(rest) = bytes.strip_prefix(b"<")
        && let Some(end) = rest.iter().take(5).position(|&byte| byte == b'>')
        && let Ok(digits) = core::str::from_utf8(&rest[..end])
        && digits.bytes().all(|byte| byte.is_ascii_digit())
        && let Ok(priority) = digits.parse::<u16>()
        && priority <= 2047
    {
        let level = match priority & 7 {
            0..=2 => Level::Emergency,
            3 => Level::Error,
            4 => Level::Warn,
            5 | 6 => Level::Info,
            _ => Level::Debug,
        };
        return (level, &rest[end + 1..]);
    }
    (Level::Info, bytes)
}

/// A userspace line that may contain invalid UTF-8 or terminal controls.
struct UserLine<'a>(&'a [u8]);

impl fmt::Display for UserLine<'_> {
    /// Prints UTF-8 as text, replacing invalid bytes and escaping controls.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for chunk in self.0.utf8_chunks() {
            let mut text = chunk.valid();
            while let Some((index, ch)) = text
                .char_indices()
                .find(|&(_, ch)| ch.is_control() && ch != '\t')
            {
                f.write_str(&text[..index])?;
                write!(f, "{}", ch.escape_debug())?;
                text = &text[index + ch.len_utf8()..];
            }
            f.write_str(text)?;
            if !chunk.invalid().is_empty() {
                f.write_char('\u{fffd}')?;
            }
        }
        Ok(())
    }
}
