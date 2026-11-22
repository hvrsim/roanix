//!
//! # Kernel Log Packets
//!
//! Wire format and storage for kernel log records.
//!
//! Every message the kernel emits becomes one self-describing *packet*: a
//! fixed header carrying the level, monotonic timestamp, sequence number and
//! origin, followed by the subsystem, source location and message text. The
//! same bytes are handed to userspace through `/dev/klog`, so the layout is
//! part of the kernel ABI and only ever grows at the end of the header.
//!
//! Writers reserve monotonically increasing sequences and publish records under
//! per-slot IRQ locks. Readers take the same lock to copy a complete packet.
//! Independent slots can be accessed concurrently. The panic path skips a busy
//! slot so it can still report if the lock owner stopped during panic handling.

use core::sync::atomic::{AtomicU64, Ordering};

use crate::sys::smp::IrqSpinLock;

/// Magic word starting every packet, `"KLOG"` in ASCII.
///
/// A reader that loses framing can scan forward for this value to resynchronize
/// on the next packet boundary.
pub const PACKET_MAGIC: u32 = 0x474f_4c4b;

/// Version of the packet layout described by this module.
pub const PACKET_VERSION: u8 = 1;

/// Size in bytes of the fixed packet header.
pub const HEADER_SIZE: usize = 40;

/// Bytes of variable-length payload a single record can carry.
pub const PAYLOAD_CAPACITY: usize = 256;

/// Largest packet any reader can observe.
pub const MAX_PACKET_SIZE: usize = HEADER_SIZE + PAYLOAD_CAPACITY;

/// Number of records the ring retains. Must be a power of two.
pub const RING_SLOTS: usize = 512;

/// Longest subsystem tag stored with a record.
pub const SUBSYSTEM_LIMIT: usize = 32;

/// Longest source path stored with a record.
pub const FILE_LIMIT: usize = 48;

/// Message text a record can always store, whatever its tag and path cost.
pub const MESSAGE_LIMIT: usize = PAYLOAD_CAPACITY - SUBSYSTEM_LIMIT - FILE_LIMIT;

const SLOT_MASK: u64 = RING_SLOTS as u64 - 1;

/// The message text did not fit and was cut short.
pub const FLAG_TRUNCATED: u8 = 1 << 0;

/// The record was submitted by userspace through `/dev/kmsg`.
pub const FLAG_USERSPACE: u8 = 1 << 1;

/// The record was emitted from the panic path with the log core bypassed.
pub const FLAG_EMERGENCY: u8 = 1 << 2;

/// Fixed-size prefix shared by every kernel log packet.
///
/// The field order is fixed for `/dev/klog` readers.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Header {
    /// Always [`PACKET_MAGIC`].
    pub magic: u32,
    /// Total packet size in bytes, header included.
    pub length: u16,
    /// Severity, see [`super::Level`].
    pub level: u8,
    /// Layout version, currently [`PACKET_VERSION`].
    pub version: u8,
    /// Monotonically increasing record number, never reused.
    pub sequence: u64,
    /// Nanoseconds since the clocksource was registered.
    pub timestamp_ns: u64,
    /// CPU that produced the record.
    pub cpu: u16,
    /// Source line, or zero when unknown.
    pub line: u16,
    /// Thread that produced the record, or zero outside thread context.
    pub thread: u32,
    /// Payload bytes holding the subsystem tag.
    pub subsystem_len: u8,
    /// Payload bytes holding the source path.
    pub file_len: u8,
    /// Payload bytes holding the message text.
    pub message_len: u16,
    /// `FLAG_*` bits describing how the record was produced.
    pub flags: u8,
    /// Reserved for future header fields, always zero.
    pub reserved: [u8; 3],
}

impl Header {
    /// Creates a zeroed header.
    const fn empty() -> Self {
        Self {
            magic: PACKET_MAGIC,
            length: HEADER_SIZE as u16,
            level: 0,
            version: PACKET_VERSION,
            sequence: 0,
            timestamp_ns: 0,
            cpu: 0,
            line: 0,
            thread: 0,
            subsystem_len: 0,
            file_len: 0,
            message_len: 0,
            flags: 0,
            reserved: [0; 3],
        }
    }

    /// Serializes the header into the first [`HEADER_SIZE`] bytes of `out`.
    fn encode(&self, out: &mut [u8; HEADER_SIZE]) {
        out[0..4].copy_from_slice(&self.magic.to_ne_bytes());
        out[4..6].copy_from_slice(&self.length.to_ne_bytes());
        out[6] = self.level;
        out[7] = self.version;
        out[8..16].copy_from_slice(&self.sequence.to_ne_bytes());
        out[16..24].copy_from_slice(&self.timestamp_ns.to_ne_bytes());
        out[24..26].copy_from_slice(&self.cpu.to_ne_bytes());
        out[26..28].copy_from_slice(&self.line.to_ne_bytes());
        out[28..32].copy_from_slice(&self.thread.to_ne_bytes());
        out[32] = self.subsystem_len;
        out[33] = self.file_len;
        out[34..36].copy_from_slice(&self.message_len.to_ne_bytes());
        out[36] = self.flags;
        out[37..40].copy_from_slice(&self.reserved);
    }
}

const _: () = assert!(size_of::<Header>() == HEADER_SIZE);

/// Fields supplied by a producer for one log record.
pub struct RecordData<'a> {
    /// Severity of the message.
    pub level: u8,
    /// `FLAG_*` bits describing how the record was produced.
    pub flags: u8,
    /// Nanoseconds since the clocksource was registered.
    pub timestamp_ns: u64,
    /// CPU producing the record.
    pub cpu: u16,
    /// Source line, or zero when unknown.
    pub line: u16,
    /// Producing thread, or zero outside thread context.
    pub thread: u32,
    /// Subsystem tag such as `mem/phys`.
    pub subsystem: &'a [u8],
    /// Source path of the call site.
    pub file: &'a [u8],
    /// Message text without a trailing newline.
    pub message: &'a [u8],
}

/// Outcome of copying one record out of the ring.
pub enum Fetch {
    /// The complete packet was copied.
    Ready,
    /// The record has been claimed but is not published yet.
    Pending,
    /// The record was overwritten. Resume from the returned sequence.
    Lost(u64),
}

/// A packet and its decoded header. A zero length denotes an unused buffer.
#[derive(Clone, Copy)]
pub struct PacketBuffer {
    bytes: [u8; MAX_PACKET_SIZE],
    length: usize,
    header: Header,
}

impl PacketBuffer {
    /// Creates an empty packet buffer.
    pub const fn new() -> Self {
        Self {
            bytes: [0; MAX_PACKET_SIZE],
            length: 0,
            header: Header::empty(),
        }
    }

    /// Returns the encoded packet bytes.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.length]
    }

    /// Returns the header of the buffered packet.
    pub fn header(&self) -> Header {
        self.header
    }

    /// Returns the subsystem tag of the buffered packet.
    pub fn subsystem(&self) -> &[u8] {
        let end = HEADER_SIZE + self.header.subsystem_len as usize;
        self.bytes().get(HEADER_SIZE..end).unwrap_or_default()
    }

    /// Returns the message text of the buffered packet.
    pub fn message(&self) -> &[u8] {
        let start =
            HEADER_SIZE + self.header.subsystem_len as usize + self.header.file_len as usize;
        let end = start + self.header.message_len as usize;
        if start >= self.length {
            return &[];
        }
        &self.bytes[start..end.min(self.length)]
    }
}

impl Default for PacketBuffer {
    fn default() -> Self {
        Self::new()
    }
}

/// Fixed-capacity multi-producer ring of kernel log records.
pub struct Ring {
    slots: [IrqSpinLock<PacketBuffer>; RING_SLOTS],
    next: AtomicU64,
    truncated: AtomicU64,
}

impl Default for Ring {
    fn default() -> Self {
        Self::new()
    }
}

impl Ring {
    /// Creates an empty ring.
    pub const fn new() -> Self {
        Self {
            slots: [const { IrqSpinLock::new(PacketBuffer::new()) }; RING_SLOTS],
            next: AtomicU64::new(0),
            truncated: AtomicU64::new(0),
        }
    }

    /// Sequence that will be assigned to the next record.
    #[inline]
    pub fn next_sequence(&self) -> u64 {
        self.next.load(Ordering::Acquire)
    }

    /// Oldest sequence the ring can still be expected to hold.
    #[inline]
    pub fn first_sequence(&self) -> u64 {
        self.next_sequence().saturating_sub(RING_SLOTS as u64)
    }

    /// Number of records whose message text did not fit in a slot.
    #[inline]
    pub fn truncated(&self) -> u64 {
        self.truncated.load(Ordering::Relaxed)
    }

    /// Publishes a record from thread or interrupt context without allocating.
    pub(super) fn append(&self, record: &RecordData<'_>) {
        let sequence = self.next.fetch_add(1, Ordering::Relaxed);
        let packet = self.encode(sequence, record);
        let slot = &self.slots[(sequence & SLOT_MASK) as usize];

        if record.flags & FLAG_EMERGENCY != 0 {
            // A CPU stopped for panic reporting may still own this slot.
            if let Some(mut slot) = slot.try_lock() {
                Self::publish(&mut slot, packet);
            }
        } else {
            Self::publish(&mut slot.lock(), packet);
        }
    }

    /// Encodes the header and payload before entering the slot's IRQ lock.
    fn encode(&self, sequence: u64, record: &RecordData<'_>) -> PacketBuffer {
        let subsystem = clamp(record.subsystem, SUBSYSTEM_LIMIT);
        let file = clamp(record.file, FILE_LIMIT);
        let room = PAYLOAD_CAPACITY - subsystem.len() - file.len();
        let message = clamp(record.message, room);

        let mut flags = record.flags;
        if message.len() != record.message.len() {
            flags |= FLAG_TRUNCATED;
            self.truncated.fetch_add(1, Ordering::Relaxed);
        }

        let header = Header {
            length: (HEADER_SIZE + subsystem.len() + file.len() + message.len()) as u16,
            level: record.level,
            sequence,
            timestamp_ns: record.timestamp_ns,
            cpu: record.cpu,
            line: record.line,
            thread: record.thread,
            subsystem_len: subsystem.len() as u8,
            file_len: file.len() as u8,
            message_len: message.len() as u16,
            flags,
            ..Header::empty()
        };

        let mut packet = PacketBuffer::new();
        let mut encoded = [0; HEADER_SIZE];
        header.encode(&mut encoded);
        packet.bytes[..HEADER_SIZE].copy_from_slice(&encoded);

        let mut offset = HEADER_SIZE;
        for part in [subsystem, file, message] {
            packet.bytes[offset..offset + part.len()].copy_from_slice(part);
            offset += part.len();
        }
        packet.length = offset;
        packet.header = header;
        packet
    }

    /// Keeps a delayed producer from overwriting a newer generation.
    fn publish(slot: &mut PacketBuffer, packet: PacketBuffer) {
        if slot.length == 0 || slot.header.sequence < packet.header.sequence {
            *slot = packet;
        }
    }

    /// Copies the complete record at `sequence` into `out` if present.
    pub fn fetch(&self, sequence: u64, out: &mut PacketBuffer) -> Fetch {
        let oldest = self.first_sequence();
        if sequence < oldest {
            return Fetch::Lost(oldest);
        }

        let slot = self.slots[(sequence & SLOT_MASK) as usize].lock();
        if slot.length == 0 || slot.header.sequence < sequence {
            Fetch::Pending
        } else if slot.header.sequence > sequence {
            Fetch::Lost(self.first_sequence())
        } else {
            *out = *slot;
            Fetch::Ready
        }
    }
}

/// Shortens `bytes` to at most `limit`, splitting on a UTF-8 boundary.
///
/// Cutting mid-sequence would hand `/dev/klog` readers an invalid string, so
/// the split walks back over continuation bytes.
fn clamp(bytes: &[u8], limit: usize) -> &[u8] {
    if bytes.len() <= limit {
        return bytes;
    }

    let mut end = limit;
    while end > 0 && bytes[end] & 0xc0 == 0x80 {
        end -= 1;
    }
    &bytes[..end]
}
