//! Kernel logging and its text and record-oriented device views.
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

    /// Maps the driver severity to a syslog priority.
    fn syslog_priority(self) -> u16 {
        match self {
            Self::Emergency => 0,
            Self::Error => 3,
            Self::Warn => 4,
            Self::Info => 6,
            Self::Debug | Self::Trace => 7,
        }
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
        let level = Level::from(record.level());
        write_message(
            level,
            level.syslog_priority(),
            tag,
            location,
            *record.args(),
        );
    }

    /// Messages are published synchronously.
    fn flush(&self) {}
}

/// Emits a driver or userspace message tagged by its origin.
pub(crate) fn emit(level: Level, target: &str, args: fmt::Arguments<'_>) {
    write_message(level, level.syslog_priority(), target, None, args);
}

/// Formats one message and publishes it to the ring before any console I/O.
fn write_message(
    level: Level,
    priority: u16,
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

    RING.lock().append(priority, text);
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
        ring.append(Level::Emergency.syslog_priority(), text);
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

/// Position of a record, with a byte offset for partial text reads.
#[derive(Clone, Copy)]
struct Cursor {
    position: u64,
    sequence: u64,
    offset: usize,
}

impl Cursor {
    fn advance(&mut self, len: usize) {
        self.position += (HEADER_SIZE + len) as u64;
        self.sequence += 1;
        self.offset = 0;
    }
}

// Each record starts with a byte length, syslog priority, and boot-relative time.
const HEADER_SIZE: usize = 12;
const RECORD_CAPACITY: usize = 64 + LINE_CAPACITY * 4;

struct Ring {
    bytes: [u8; RING_CAPACITY],
    oldest: Cursor,
    end: u64,
}

impl Ring {
    const fn new() -> Self {
        Self {
            bytes: [0; RING_CAPACITY],
            oldest: Cursor {
                position: 0,
                sequence: 0,
                offset: 0,
            },
            end: 0,
        }
    }

    fn append(&mut self, priority: u16, text: &[u8]) {
        debug_assert!(text.len() <= LINE_CAPACITY && text.last() == Some(&b'\n'));
        let end = self.end + (HEADER_SIZE + text.len()) as u64;
        while end - self.oldest.position > RING_CAPACITY as u64 {
            let (len, _, _) = self.header(self.oldest.position);
            self.oldest.advance(len);
        }

        let mut header = [0; HEADER_SIZE];
        header[..2].copy_from_slice(&(text.len() as u16).to_le_bytes());
        header[2..4].copy_from_slice(&priority.to_le_bytes());
        let usec = crate::sys::clock::monotonic_ns_or_zero() / 1000;
        header[4..].copy_from_slice(&usec.to_le_bytes());
        self.copy_in(self.end, &header);
        self.copy_in(self.end + HEADER_SIZE as u64, text);
        self.end = end;
    }

    fn header(&self, position: u64) -> (usize, u16, u64) {
        let mut header = [0; HEADER_SIZE];
        self.copy_out(position, &mut header);
        let len = u16::from_le_bytes(header[..2].try_into().unwrap()) as usize;
        let priority = u16::from_le_bytes(header[2..4].try_into().unwrap());
        let usec = u64::from_le_bytes(header[4..].try_into().unwrap());
        (len, priority, usec)
    }

    fn read_text(&self, cursor: &mut Cursor, output: &mut [u8]) -> usize {
        let mut written = 0;
        while written < output.len() && cursor.position < self.end {
            let (len, _, _) = self.header(cursor.position);
            let count = (len - cursor.offset).min(output.len() - written);
            let position = cursor.position + (HEADER_SIZE + cursor.offset) as u64;
            self.copy_out(position, &mut output[written..written + count]);
            written += count;
            cursor.offset += count;
            if cursor.offset == len {
                cursor.advance(len);
            }
        }
        written
    }

    fn copy_in(&mut self, position: u64, input: &[u8]) {
        let index = position as usize % RING_CAPACITY;
        let first = input.len().min(RING_CAPACITY - index);
        self.bytes[index..index + first].copy_from_slice(&input[..first]);
        self.bytes[..input.len() - first].copy_from_slice(&input[first..]);
    }

    fn copy_out(&self, position: u64, output: &mut [u8]) {
        let index = position as usize % RING_CAPACITY;
        let first = output.len().min(RING_CAPACITY - index);
        let count = output.len();
        output[..first].copy_from_slice(&self.bytes[index..index + first]);
        output[first..].copy_from_slice(&self.bytes[..count - first]);
    }
}

/// Formats one record for journald using the Linux kmsg wire format.
fn format_record(priority: u16, sequence: u64, usec: u64, text: &[u8], output: &mut [u8]) -> usize {
    struct Output<'a>(&'a mut [u8]);

    impl fmt::Write for Output<'_> {
        fn write_str(&mut self, text: &str) -> fmt::Result {
            let (head, tail) = core::mem::take(&mut self.0).split_at_mut(text.len());
            head.copy_from_slice(text.as_bytes());
            self.0 = tail;
            Ok(())
        }
    }

    let capacity = output.len();
    let mut output = Output(output);
    write!(output, "{priority},{sequence},{usec},-;").unwrap();
    // Omit the native severity glyph. The record header carries the priority.
    let message = &text[..text.len() - 1];
    let message = if message
        .get(0..4)
        .is_some_and(|prefix| prefix[0] == b'[' && prefix[2..] == *b"] ")
    {
        &message[4..]
    } else {
        message
    };
    for &byte in message {
        match byte {
            b' '..=b'~' if byte != b'\\' => {
                output.write_char(char::from(byte)).unwrap();
            }
            _ => write!(output, "\\x{byte:02x}").unwrap(),
        }
    }
    output.write_char('\n').unwrap();
    capacity - output.0.len()
}

/// State shared by descriptors that refer to the same open file description.
/// Read and write operations serialize independently.
struct OpenLog {
    cursor: Option<Mutex<Cursor>>,
    input: Mutex<PendingLine>,
}

/// Non-seekable views of the same kernel log.
struct Kmsg {
    records: bool,
}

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
        let cursor = (flags & OpenFlags::READ.bits() != 0).then(|| Mutex::new(RING.lock().oldest));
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
                let ring = RING.lock();
                let mut next = *cursor;
                if next.position < ring.oldest.position {
                    next = ring.oldest;
                }

                if self.records && cursor.position < next.position {
                    *cursor = next;
                    return Err(Error::BrokenPipe);
                }

                let count = if next.position == ring.end {
                    0
                } else if self.records {
                    let mut text = [0; LINE_CAPACITY];
                    let (len, priority, usec) = ring.header(next.position);
                    ring.copy_out(next.position + HEADER_SIZE as u64, &mut text[..len]);
                    drop(ring);
                    let count = format_record(
                        priority,
                        next.sequence,
                        usec,
                        &text[..len],
                        &mut bytes[..RECORD_CAPACITY],
                    );
                    next.advance(len);
                    count
                } else {
                    let count = ring.read_text(&mut next, &mut bytes[..capacity]);
                    drop(ring);
                    count
                };

                if count != 0 {
                    if count > capacity {
                        return Err(Error::InvalidArgument);
                    }
                    sink.store(0, &bytes[..count])
                        .map_err(|_| Error::InvalidArgument)?;
                    *cursor = next;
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
            if cursor.position < RING.lock().end {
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
    for (name, records) in [
        (b"kmsg".as_slice(), false),
        (b"kmsg-records".as_slice(), true),
    ] {
        devfs.create_device(
            OwnerId::KERNEL,
            devfs.root_id(),
            name,
            DeviceNodeKind::Character,
            0o600,
            Arc::new(Kmsg { records }),
        )?;
    }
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
        let (level, priority, message) = split_priority(&self.bytes[..self.len]);
        if !message.is_empty() {
            write_message(
                level,
                priority,
                "",
                None,
                format_args!("{}", UserLine(message)),
            );
        }
        self.len = 0;
    }
}

/// Parses an optional syslog priority prefix used by service managers.
fn split_priority(bytes: &[u8]) -> (Level, u16, &[u8]) {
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
        // Keep the severity, but use LOG_USER for kernel or unknown facilities.
        let priority = if (8..=191).contains(&priority) {
            priority
        } else {
            8 | (priority & 7)
        };
        return (level, priority, &rest[end + 1..]);
    }
    (Level::Info, 8 | Level::Info.syslog_priority(), bytes)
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
