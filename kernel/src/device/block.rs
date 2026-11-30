//! Kernel-owned block layer.
//!
//! Drivers register logical-block callbacks. The kernel publishes each disk
//! in devfs, discovers partitions, and adapts byte I/O into hardware transfers.
//!
//! A disk and its partitions share a callback admission gate and one table
//! of active write ranges. Transfers acquire a module pin before calling the
//! driver. Writers may sleep while waiting for an overlapping range to drain.
//! Removal closes disk admission and checks transfers and mount claims before
//! withdrawing device nodes.

use alloc::{
    boxed::Box,
    collections::BTreeMap,
    string::ToString,
    sync::{Arc, Weak},
    vec::Vec,
};
use core::{
    ffi::c_void,
    mem::{MaybeUninit, size_of},
    ops::Range,
    sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering},
};

use crate::{
    device::{
        error::{self, Error, Result},
        module::{self, Module},
        obj::{ObjHeader, ObjState, framework_object},
    },
    fs::{
        Error as FsError, PollEvents, Result as FsResult,
        devfs::{self, BlockIdentity, DevNodeId, DeviceNodeKind, DeviceNodeOps, PartitionInfo},
    },
    mem::{IoSink, IoSource},
    sys::{
        event::Event,
        sync::{Mutex, Once, ReadGuard, RwLock},
    },
};

/// Target transfer size when adapting a file request to whole-block I/O.
const IO_BATCH_BYTES: usize = 128 * 1024;

/// Byte length of the current block operation table at the module ABI.
const BLOCK_OPS_SIZE: usize = 64;
/// Largest logical block size accepted at disk registration.
const MAX_LOGICAL_BLOCK_SIZE: u32 = 1024 * 1024;

/// Size-prefixed hardware block operation table used by ABI v2 modules.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct BlockOps {
    /// Byte count advertised by the caller of the block ABI.
    pub size: u32,
    /// Driver-supplied operation flags copied at registration.
    pub flags: u32,
    /// Opaque hardware state passed to each callback.
    pub context: *mut c_void,
    /// Bytes in one addressable logical block.
    pub logical_block_size: u32,
    /// Maximum block count per callback. Zero leaves requests uncapped.
    pub max_transfer_blocks: u32,
    /// Total logical blocks exposed by the hardware.
    pub block_count: u64,
    /// Required callback that fills a buffer with the requested blocks.
    pub read: Option<unsafe extern "C" fn(*mut c_void, u64, u32, *mut u8) -> i32>,
    /// Optional callback that writes exact logical blocks from a buffer.
    pub write: Option<unsafe extern "C" fn(*mut c_void, u64, u32, *const u8) -> i32>,
    /// Optional callback that commits pending writes to stable media.
    pub flush: Option<unsafe extern "C" fn(*mut c_void) -> i32>,
    /// Optional callback that releases the requested hardware block range.
    pub discard: Option<unsafe extern "C" fn(*mut c_void, u64, u32) -> i32>,
}

const _: () = assert!(size_of::<BlockOps>() == BLOCK_OPS_SIZE);

/// Hardware and synchronization shared by a disk and all its partitions.
struct Disk {
    /// Module that owns the hardware callbacks and their context.
    owner: Arc<Module>,
    /// Validated callback table and geometry shared by all partitions.
    ops: BlockOps,
    /// Optional hardware identity provided at registration.
    identity: Option<Arc<BlockIdentity>>,
    /// Exclusion for overlapping writes, including read-modify-write boundaries.
    write_ranges: WriteRanges,
    /// Serializes new claims, partition registration, and disk removal.
    lifecycle: Mutex<()>,
    /// Protects mounted ranges against conflicting claims and raw writes.
    claims: RwLock<Vec<ClaimRange>>,
    /// Number of admitted operations, or the closed-admission sentinel.
    activity: AtomicUsize,
}

// SAFETY: the module ABI requires its opaque callback context to support
// concurrent calls. Callback pins keep the module resident during invocation.
unsafe impl Send for Disk {}
// SAFETY: the module ABI supports concurrent use of the callback context.
unsafe impl Sync for Disk {}

/// Activity counter value that prevents new disk operations.
const DISK_CLOSED: usize = usize::MAX;

/// Retains the callback context and module across an operation or partition scan.
struct DiskActivity<'disk> {
    /// Disk whose admitted-operation count this guard holds.
    disk: &'disk Disk,
    /// Keeps the hardware callback code and context resident.
    _module: module::ModuleGuard,
}

impl Drop for DiskActivity<'_> {
    /// Releases the disk activity count before dropping the module pin.
    fn drop(&mut self) {
        self.disk.activity.fetch_sub(1, Ordering::Release);
    }
}

impl Disk {
    /// Admits an operation while retaining the hardware module and callback context.
    fn pin(&self) -> Result<DiskActivity<'_>> {
        let module = module::pin(&self.owner, false)?;
        self.activity
            .try_update(Ordering::AcqRel, Ordering::Acquire, |activity| {
                (activity < DISK_CLOSED - 1).then(|| activity + 1)
            })
            .map_err(|_| Error::Busy)?;
        Ok(DiskActivity {
            disk: self,
            _module: module,
        })
    }

    /// Reads an exact, validated hardware range while retaining the callback context.
    fn read_blocks(&self, lba: u64, blocks: u32, buffer: &mut [u8]) -> Result<()> {
        let callback = self.ops.read.ok_or(Error::Unsupported)?;
        let _pin = self.pin()?;
        // SAFETY: registration copied and validated the callback table, and
        // `BlockDevice` verified that this slice has exactly the transfer size.
        error::from_status(unsafe { callback(self.ops.context, lba, blocks, buffer.as_mut_ptr()) })
    }

    /// Writes an exact, validated hardware range while retaining the callback context.
    fn write_blocks(&self, lba: u64, blocks: u32, buffer: &[u8]) -> Result<()> {
        let callback = self.ops.write.ok_or(Error::ReadOnly)?;
        let _pin = self.pin()?;
        // SAFETY: the callback and exact-size readable slice satisfy the ABI.
        error::from_status(unsafe { callback(self.ops.context, lba, blocks, buffer.as_ptr()) })
    }

    /// Runs the hardware flush callback when the disk provides one.
    fn flush(&self) -> Result<()> {
        let Some(callback) = self.ops.flush else {
            return Ok(());
        };
        let _pin = self.pin()?;
        // SAFETY: the callback table remains live under the module pin.
        error::from_status(unsafe { callback(self.ops.context) })
    }

    /// Passes a validated hardware range to the optional discard callback.
    fn discard(&self, lba: u64, blocks: u32) -> Result<()> {
        let callback = self.ops.discard.ok_or(Error::Unsupported)?;
        let _pin = self.pin()?;
        // SAFETY: the callback table remains live under the module pin.
        error::from_status(unsafe { callback(self.ops.context, lba, blocks) })
    }

    /// Reports whether the hardware provides a block write callback.
    fn writable(&self) -> bool {
        self.ops.write.is_some()
    }
}

/// Published whole disks and partitions that can be found by name.
struct Registry {
    /// Holds registered address spaces by their devfs basename.
    devices: Mutex<BTreeMap<Box<str>, Arc<BlockDevice>>>,
}

/// Block device registry initialized before hardware modules probe.
static REGISTRY: Once<Registry> = Once::new();

/// Initializes the block registry before driver modules can register devices.
pub fn init() {
    REGISTRY.call_once(|| Registry {
        devices: Mutex::new(BTreeMap::new()),
    });
}

/// Returns the initialized block registry or an initialization error.
fn registry() -> Result<&'static Registry> {
    REGISTRY.get().ok_or(Error::NotInitialized)
}

/// One kernel-managed block address space.
#[repr(C)]
pub struct BlockDevice {
    /// ABI identity and lifecycle of this address space.
    header: ObjHeader,
    /// Basename published in devfs and the block registry.
    name: Box<str>,
    /// Unique GPT identifier in on-disk byte order, when available.
    partition_uuid: Option<[u8; 16]>,
    /// Hardware operations and synchronization shared with related partitions.
    disk: Arc<Disk>,
    /// Address space from which this partition was carved.
    parent: Option<Arc<BlockDevice>>,
    /// Partition references that avoid an ownership cycle with their parent.
    children: Mutex<Vec<Weak<BlockDevice>>>,
    /// First hardware LBA covered by this address space.
    disk_start: u64,
    /// Number of logical blocks visible through this address space.
    block_count: u64,
    /// Registration receipt for removing the published node.
    devfs_node: Mutex<Option<DevNodeId>>,
    /// Mount and consumer claims that prevent removal.
    claims: AtomicU64,
    /// Records whether the whole disk's initial partition scan was started.
    scanned: AtomicBool,
}

framework_object!(BlockDevice);

impl BlockDevice {
    /// Returns the registered devfs basename.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Returns the hardware block size in bytes.
    pub fn logical_block_size(&self) -> u32 {
        self.disk.ops.logical_block_size
    }

    /// Returns the number of logical blocks in this address space.
    pub const fn block_count(&self) -> u64 {
        self.block_count
    }

    /// Returns the byte length of this disk or partition.
    pub fn size_bytes(&self) -> u64 {
        self.block_count
            .saturating_mul(u64::from(self.logical_block_size()))
    }

    /// Reports whether this address space supports writes.
    pub fn writable(&self) -> bool {
        self.disk.writable()
    }

    /// Validates the requested block range and its exact buffer length.
    fn check_transfer(&self, lba: u64, blocks: u32, length: usize) -> Result<()> {
        if blocks == 0 {
            return (length == 0).then_some(()).ok_or(Error::InvalidArgument);
        }

        let end = lba
            .checked_add(u64::from(blocks))
            .ok_or(Error::InvalidArgument)?;
        let expected = usize::try_from(u64::from(blocks) * u64::from(self.logical_block_size()))
            .map_err(|_| Error::InvalidArgument)?;
        if end > self.block_count || length != expected {
            return Err(Error::InvalidArgument);
        }
        Ok(())
    }

    /// Reads the exact block count, splitting large requests at the hardware limit.
    pub fn read_blocks(&self, lba: u64, blocks: u32, buffer: &mut [u8]) -> Result<()> {
        self.check_transfer(lba, blocks, buffer.len())?;
        if blocks == 0 {
            return Ok(());
        }

        let mut remaining = buffer;
        for (at, count) in self.chunks(lba, blocks) {
            let bytes = count as usize * self.logical_block_size() as usize;
            let (chunk, tail) = remaining.split_at_mut(bytes);
            self.disk.read_blocks(at, count, chunk)?;
            remaining = tail;
        }
        Ok(())
    }

    /// Partitions translate their LBAs before splitting a request for the disk.
    fn chunks(&self, lba: u64, mut blocks: u32) -> impl Iterator<Item = (u64, u32)> {
        let mut at = self.disk_start + lba;
        let limit = match self.disk.ops.max_transfer_blocks {
            0 => u32::MAX,
            limit => limit,
        };
        core::iter::from_fn(move || {
            if blocks == 0 {
                return None;
            }
            let count = blocks.min(limit);
            let chunk = (at, count);
            at += u64::from(count);
            blocks -= count;
            Some(chunk)
        })
    }

    /// Serializes the affected hardware range and writes the requested blocks.
    pub fn write_blocks(&self, lba: u64, blocks: u32, buffer: &[u8]) -> Result<()> {
        self.check_transfer(lba, blocks, buffer.len())?;
        if blocks == 0 {
            return Ok(());
        }
        let _admission = self.raw_write_admission(lba..lba + u64::from(blocks))?;
        self.write_claimed_blocks(lba, blocks, buffer)
    }

    /// Writes through an exclusive mount or an admitted raw operation.
    fn write_claimed_blocks(&self, lba: u64, blocks: u32, buffer: &[u8]) -> Result<()> {
        self.check_transfer(lba, blocks, buffer.len())?;
        if blocks == 0 {
            return Ok(());
        }

        let first = self.disk_start + lba;
        let _range = self
            .disk
            .write_ranges
            .lock(first..first + u64::from(blocks));
        self.write_blocks_locked(lba, blocks, buffer)
    }

    /// Writes exact blocks while the caller owns the complete hardware range,
    /// including any partially written blocks prepared in a bounce buffer.
    fn write_blocks_locked(&self, lba: u64, blocks: u32, buffer: &[u8]) -> Result<()> {
        let mut remaining = buffer;
        for (at, count) in self.chunks(lba, blocks) {
            let bytes = count as usize * self.logical_block_size() as usize;
            let (chunk, tail) = remaining.split_at(bytes);
            self.disk.write_blocks(at, count, chunk)?;
            remaining = tail;
        }
        Ok(())
    }

    /// Excludes writes across the shared disk while asking the hardware to flush.
    pub fn flush(&self) -> Result<()> {
        let _range = self.disk.write_ranges.lock(0..u64::MAX);
        self.disk.flush()
    }

    /// Discards the requested logical blocks under the same exclusion used by writers.
    pub fn discard(&self, lba: u64, blocks: u32) -> Result<()> {
        self.check_transfer(
            lba,
            blocks,
            blocks as usize * self.logical_block_size() as usize,
        )?;
        if blocks == 0 {
            return Ok(());
        }
        let _admission = self.raw_write_admission(lba..lba + u64::from(blocks))?;
        let first = self.disk_start + lba;
        let _range = self
            .disk
            .write_ranges
            .lock(first..first + u64::from(blocks));
        for (at, count) in self.chunks(lba, blocks) {
            self.disk.discard(at, count)?;
        }
        Ok(())
    }

    /// Reads up to the end of the address space and buffers partial edge blocks.
    pub fn read_bytes(&self, offset: u64, buffer: &mut [u8]) -> Result<usize> {
        let available = self.size_bytes().saturating_sub(offset);
        let length = buffer
            .len()
            .min(usize::try_from(available).unwrap_or(usize::MAX));
        if length == 0 {
            return Ok(0);
        }

        let bs = self.logical_block_size() as usize;
        let first = offset / bs as u64;
        let leading = offset as usize % bs;
        if leading == 0 && length % bs == 0 {
            self.read_blocks(first, (length / bs) as u32, &mut buffer[..length])?;
            return Ok(length);
        }

        let mut bounce = block_buffer(bs)?;
        let mut done = 0usize;
        let mut lba = first;
        if leading != 0 {
            self.read_blocks(lba, 1, &mut bounce)?;
            let take = length.min(bs - leading);
            buffer[..take].copy_from_slice(&bounce[leading..leading + take]);
            done += take;
            lba += 1;
        }

        let middle = (length - done) / bs * bs;
        if middle != 0 {
            self.read_blocks(lba, (middle / bs) as u32, &mut buffer[done..done + middle])?;
            done += middle;
            lba += (middle / bs) as u64;
        }

        if done != length {
            self.read_blocks(lba, 1, &mut bounce)?;
            let tail = length - done;
            buffer[done..length].copy_from_slice(&bounce[..tail]);
        }
        Ok(length)
    }

    /// Reads through a temporary transfer buffer sized independently of
    /// user-page boundaries.
    pub fn read_into(&self, offset: u64, sink: &mut IoSink<'_>) -> FsResult<usize> {
        let length = sink
            .len()
            .min(usize::try_from(self.size_bytes().saturating_sub(offset)).unwrap_or(usize::MAX));
        if length == 0 {
            return Ok(0);
        }
        let mut buffer = block_buffer(length.min(IO_BATCH_BYTES)).map_err(FsError::from)?;
        let mut done = 0;
        while done < length {
            let take = buffer.len().min(length - done);
            match self.read_bytes(offset + done as u64, &mut buffer[..take]) {
                Ok(count) if count == take => {}
                _ if done != 0 => return Ok(done),
                Ok(_) => return Err(FsError::Io),
                Err(error) => return Err(FsError::from(error)),
            }
            let mut copied = 0;
            while copied < take {
                let mut window = match sink.window(done, take - copied) {
                    Ok(window) => window,
                    Err(_) if done != 0 => return Ok(done),
                    Err(_) => return Err(FsError::InvalidArgument),
                };
                let count = window.len();
                if count == 0 {
                    return Err(FsError::Io);
                }
                window.copy_from_slice(&buffer[copied..copied + count]);
                copied += count;
                done += count;
            }
        }
        Ok(done)
    }

    /// Gathers page windows into a bounded batch before submitting a write.
    /// A user fault cannot leave a partially initialized device request.
    pub fn write_from(&self, offset: u64, source: &IoSource<'_>) -> FsResult<usize> {
        if source.is_empty() {
            return Ok(0);
        }
        let mut buffer = block_buffer(source.len().min(IO_BATCH_BYTES)).map_err(FsError::from)?;
        let mut done = 0;
        while done < source.len() {
            let take = buffer.len().min(source.len() - done);
            let at = offset
                .checked_add(done as u64)
                .ok_or(FsError::InvalidArgument)?;
            let result = source
                .load(done, &mut buffer[..take])
                .map_err(|_| FsError::InvalidArgument)
                .and_then(|()| self.write_bytes(at, &buffer[..take]).map_err(FsError::from));
            match result {
                Ok(count) => {
                    done += count;
                    if count < take {
                        break;
                    }
                }
                Err(_) if done != 0 => break,
                Err(error) => return Err(error),
            }
        }
        Ok(done)
    }

    /// Writes a byte range, preserving untouched bytes at partial block boundaries.
    pub fn write_bytes(&self, offset: u64, buffer: &[u8]) -> Result<usize> {
        let end = offset
            .checked_add(buffer.len() as u64)
            .ok_or(Error::InvalidArgument)?;
        if end > self.size_bytes() {
            return Err(Error::NoSpace);
        }
        if buffer.is_empty() {
            return Ok(0);
        }

        let block_size = u64::from(self.logical_block_size());
        let _admission = self.raw_write_admission(offset / block_size..end.div_ceil(block_size))?;
        self.write_claimed_bytes(offset, buffer)
    }

    /// Performs a bounded byte write after the caller establishes admission.
    fn write_claimed_bytes(&self, offset: u64, buffer: &[u8]) -> Result<usize> {
        let end = offset
            .checked_add(buffer.len() as u64)
            .ok_or(Error::InvalidArgument)?;
        if end > self.size_bytes() {
            return Err(Error::NoSpace);
        }
        if buffer.is_empty() {
            return Ok(0);
        }

        let bs = self.logical_block_size() as usize;
        let first = offset / bs as u64;
        let leading = offset as usize % bs;
        let range_start = self.disk_start + first;
        let range_end = self.disk_start + end.div_ceil(bs as u64);
        let _range = self.disk.write_ranges.lock(range_start..range_end);
        if leading == 0 && buffer.len().is_multiple_of(bs) {
            self.write_blocks_locked(first, (buffer.len() / bs) as u32, buffer)?;
            return Ok(buffer.len());
        }

        let mut bounce = block_buffer(bs)?;
        let mut done = 0usize;
        let mut lba = first;
        if leading != 0 {
            self.read_blocks(lba, 1, &mut bounce)?;
            let take = buffer.len().min(bs - leading);
            bounce[leading..leading + take].copy_from_slice(&buffer[..take]);
            self.write_blocks_locked(lba, 1, &bounce)?;
            done += take;
            lba += 1;
        }

        let middle = (buffer.len() - done) / bs * bs;
        if middle != 0 {
            self.write_blocks_locked(lba, (middle / bs) as u32, &buffer[done..done + middle])?;
            done += middle;
            lba += (middle / bs) as u64;
        }

        if done != buffer.len() {
            self.read_blocks(lba, 1, &mut bounce)?;
            let tail = buffer.len() - done;
            bounce[..tail].copy_from_slice(&buffer[done..]);
            self.write_blocks_locked(lba, 1, &bounce)?;
        }
        Ok(buffer.len())
    }

    /// Keeps a raw write admitted until its hardware transfer finishes.
    fn raw_write_admission(&self, blocks: Range<u64>) -> Result<ReadGuard<'_, Vec<ClaimRange>>> {
        let range = self.disk_start + blocks.start..self.disk_start + blocks.end;
        let claims = self.disk.claims.read();

        if claims.iter().any(|claim| overlaps(&claim.blocks, &range)) {
            return Err(Error::Busy);
        }

        Ok(claims)
    }

    /// Acquires a shared read claim without racing device removal or a writable mount.
    pub fn claim(self: &Arc<Self>) -> Result<BlockClaim> {
        self.claim_range(false)
    }

    /// Acquires exclusive access to this partition or whole-disk range.
    pub(crate) fn claim_writable(self: &Arc<Self>) -> Result<BlockClaim> {
        if !self.writable() {
            return Err(Error::ReadOnly);
        }

        self.claim_range(true)
    }

    /// Publishes a range lease while disk and partition removal are excluded.
    fn claim_range(self: &Arc<Self>, writable: bool) -> Result<BlockClaim> {
        let _pin = self.disk.pin()?;
        let _lifecycle = self.disk.lifecycle.lock();
        if self.header.state() != ObjState::Live {
            return Err(Error::NoDevice);
        }

        let lease = ClaimRange {
            blocks: self.disk_start..self.disk_start + self.block_count,
            writable,
        };
        let mut claims = self.disk.claims.write();
        if claims.iter().any(|claim| {
            (claim.writable || lease.writable) && overlaps(&claim.blocks, &lease.blocks)
        }) {
            return Err(Error::Busy);
        }

        claims.try_reserve(1).map_err(|_| Error::OutOfMemory)?;
        self.claims
            .try_update(Ordering::AcqRel, Ordering::Acquire, |count| {
                count.checked_add(1)
            })
            .map_err(|_| Error::Busy)?;
        claims.push(lease.clone());

        Ok(BlockClaim {
            device: self.clone(),
            lease,
        })
    }

    /// Reports whether flush requests reach the hardware.
    pub(crate) fn supports_flush(&self) -> bool {
        self.disk.ops.flush.is_some()
    }
}

/// Allocates a zeroed bounce buffer and reports allocation failure to the caller.
fn block_buffer(size: usize) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    bytes
        .try_reserve_exact(size)
        .map_err(|_| Error::OutOfMemory)?;
    bytes.resize(size, 0);
    Ok(bytes)
}

impl DeviceNodeOps for BlockDevice {
    /// Admits an open only while the hardware module is accepting operations.
    fn open(&self, _flags: u32) -> FsResult<usize> {
        // The short-lived pin is a state gate: once module unload begins, no
        // new devfs open can race the final idle check and callback teardown.
        let _pin = self.disk.pin().map_err(|_| FsError::Io)?;
        Ok(0)
    }

    /// Copies bytes into the file sink using bounded block reads.
    fn read_at(&self, offset: u64, sink: &mut IoSink<'_>) -> FsResult<usize> {
        self.read_into(offset, sink)
    }

    /// Copies bytes from the file source using bounded block writes.
    fn write_at(&self, offset: u64, source: &IoSource<'_>) -> FsResult<usize> {
        self.write_from(offset, source)
    }

    /// Reports generic block-file readiness based on write support.
    fn poll(
        &self,
        _context: usize,
        _offset: u64,
        events: PollEvents,
        _flags: u32,
    ) -> FsResult<PollEvents> {
        let ready = PollEvents::IN
            | PollEvents::RDNORM
            | if self.writable() {
                PollEvents::OUT | PollEvents::WRNORM
            } else {
                PollEvents::empty()
            };
        Ok(events & ready)
    }

    /// Reports the device capacity to the filesystem layer.
    fn size(&self) -> u64 {
        self.size_bytes()
    }

    /// Flushes pending writes through the hardware callback.
    fn sync(&self) -> FsResult<()> {
        self.flush().map_err(FsError::from)
    }
}

/// Hardware range and access granted to a mounted filesystem or pager.
#[derive(Clone, PartialEq, Eq)]
struct ClaimRange {
    blocks: Range<u64>,
    writable: bool,
}

/// A range lease that also keeps the underlying device registered.
pub struct BlockClaim {
    device: Arc<BlockDevice>,
    lease: ClaimRange,
}

impl BlockClaim {
    /// Borrows the address space protected by this claim.
    pub fn device(&self) -> &Arc<BlockDevice> {
        &self.device
    }

    /// Reports whether the claim permits writes to this range.
    pub(crate) fn writable(&self) -> bool {
        self.lease.writable
    }

    /// Issues an exact block transfer through a writable claim.
    pub(crate) fn write_blocks(&self, lba: u64, blocks: u32, bytes: &[u8]) -> Result<()> {
        if !self.writable() {
            return Err(Error::ReadOnly);
        }

        self.device.write_claimed_blocks(lba, blocks, bytes)
    }

    /// Writes a byte range through a writable claim.
    pub(crate) fn write_bytes(&self, offset: u64, bytes: &[u8]) -> Result<usize> {
        if !self.writable() {
            return Err(Error::ReadOnly);
        }

        self.device.write_claimed_bytes(offset, bytes)
    }
}

impl Drop for BlockClaim {
    /// Withdraws the range before dropping the device's last removal pin.
    fn drop(&mut self) {
        let mut claims = self.device.disk.claims.write();
        let index = claims
            .iter()
            .position(|claim| *claim == self.lease)
            .expect("block claim must remain registered until release");
        claims.swap_remove(index);
        self.device.claims.fetch_sub(1, Ordering::AcqRel);
    }
}

/// Copies a module's size-prefixed operation table and optional identity.
///
/// # Safety
/// `operations` must address its declared readable prefix.
pub unsafe fn copy_registration(
    operations: *const BlockOps,
) -> Result<(BlockOps, Option<BlockIdentity>)> {
    if operations.is_null() {
        return Err(Error::InvalidArgument);
    }
    // SAFETY: size is the first mandatory field of the ABI record.
    let declared = unsafe { (*operations).size as usize };
    if declared < BLOCK_OPS_SIZE {
        return Err(Error::InvalidArgument);
    }
    let mut copied = MaybeUninit::<BlockOps>::zeroed();
    // SAFETY: both records contain at least `BLOCK_OPS_SIZE` readable bytes.
    let ops = unsafe {
        core::ptr::copy_nonoverlapping(
            operations.cast::<u8>(),
            copied.as_mut_ptr().cast::<u8>(),
            BLOCK_OPS_SIZE,
        );
        copied.assume_init()
    };
    let identity = if declared >= BLOCK_OPS_SIZE + size_of::<BlockIdentity>() {
        // SAFETY: the declared record contains the complete identity after
        // the original operations prefix. Its fields accept all byte values.
        Some(unsafe {
            operations
                .cast::<u8>()
                .add(BLOCK_OPS_SIZE)
                .cast::<BlockIdentity>()
                .read_unaligned()
        })
    } else {
        None
    };

    Ok((ops, identity))
}

/// Registers a module-backed disk before its initial partition scan.
pub fn register_module(
    owner: Arc<Module>,
    name: &str,
    ops: BlockOps,
    identity: Option<BlockIdentity>,
) -> Result<Arc<BlockDevice>> {
    if ops.read.is_none()
        || ops.logical_block_size < 512
        || !ops.logical_block_size.is_power_of_two()
        || ops.logical_block_size > MAX_LOGICAL_BLOCK_SIZE
        || ops.block_count == 0
        || ops
            .block_count
            .checked_mul(u64::from(ops.logical_block_size))
            .is_none()
    {
        return Err(Error::InvalidArgument);
    }
    let disk = Arc::new(Disk {
        owner,
        ops,
        identity: identity.map(Arc::new),
        write_ranges: WriteRanges::new(),
        claims: RwLock::new(Vec::new()),
        lifecycle: Mutex::new(()),
        activity: AtomicUsize::new(0),
    });
    register(name, disk, None, 0, ops.block_count, None)
}

/// Registers a linear partition sharing its parent's backend and write ranges.
pub fn register_partition(
    name: &str,
    parent: Arc<BlockDevice>,
    number: usize,
    first: u64,
    block_count: u64,
    partition_uuid: Option<[u8; 16]>,
) -> Result<Arc<BlockDevice>> {
    let _lifecycle = parent.disk.lifecycle.lock();
    if parent.header.state() != ObjState::Live {
        return Err(Error::NoDevice);
    }
    if block_count == 0
        || first
            .checked_add(block_count)
            .is_none_or(|end| end > parent.block_count)
    {
        return Err(Error::InvalidArgument);
    }
    let disk_start = parent
        .disk_start
        .checked_add(first)
        .ok_or(Error::InvalidArgument)?;
    register(
        name,
        parent.disk.clone(),
        Some((parent.clone(), number)),
        disk_start,
        block_count,
        partition_uuid,
    )
}

/// Publishes a block address space with devfs metadata and records its parent.
fn register(
    name: &str,
    disk: Arc<Disk>,
    partition: Option<(Arc<BlockDevice>, usize)>,
    disk_start: u64,
    block_count: u64,
    partition_uuid: Option<[u8; 16]>,
) -> Result<Arc<BlockDevice>> {
    if name.is_empty() || name.len() > 255 || name.bytes().any(|byte| byte == b'/') {
        return Err(Error::InvalidArgument);
    }
    let registry = registry()?;
    if registry.devices.lock().contains_key(name) {
        return Err(Error::AlreadyExists);
    }

    let devfs = devfs::global()?;
    // The disk registration already bounds its full size in bytes. Offsets
    // and lengths in sysfs use 512-byte sectors even on a 4 KiB logical disk.
    let sectors_per_block = u64::from(disk.ops.logical_block_size / 512);
    let metadata = partition.as_ref().map(|(parent, number)| PartitionInfo {
        disk: Arc::from(parent.name()),
        number: *number,
        start: disk_start * sectors_per_block,
        uuid: partition_uuid,
    });
    let parent = partition.map(|(parent, _)| parent);
    let device = Arc::new(BlockDevice {
        header: ObjHeader::new(),
        name: name.to_string().into_boxed_str(),
        partition_uuid,
        disk,
        parent: parent.clone(),
        children: Mutex::new(Vec::new()),
        disk_start,
        block_count,
        devfs_node: Mutex::new(None),
        claims: AtomicU64::new(0),
        scanned: AtomicBool::new(false),
    });

    let node_id = match devfs.create_device(
        module::devfs_owner(Some(&device.disk.owner)),
        devfs.root_id(),
        name.as_bytes(),
        DeviceNodeKind::Block {
            sectors: block_count * sectors_per_block,
            identity: device.disk.identity.clone(),
            partition: metadata,
        },
        0o660,
        device.clone(),
    ) {
        Ok(id) => id,
        Err(error) => {
            device.header.poison();
            return Err(error.into());
        }
    };

    *device.devfs_node.lock() = Some(node_id);
    registry
        .devices
        .lock()
        .insert(device.name.clone(), device.clone());
    if let Some(parent) = parent {
        parent.children.lock().push(Arc::downgrade(&device));
    }
    Ok(device)
}

/// Scans a fully published whole disk exactly once.
pub fn rescan(device: &Arc<BlockDevice>) -> Result<()> {
    if device.parent.is_some() {
        return Err(Error::WrongKind);
    }
    let _scan = device.disk.pin()?;
    if device
        .scanned
        .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
        .is_ok()
    {
        crate::fs::partition::scan(device);
    }
    Ok(())
}

/// Finds a registered disk or partition by its devfs basename.
pub fn find(name: &str) -> Result<Arc<BlockDevice>> {
    registry()?
        .devices
        .lock()
        .get(name)
        .cloned()
        .ok_or(Error::NotFound)
}

/// Finds a partition by its GPT unique identifier in on-disk byte order.
pub fn find_partition(uuid: [u8; 16]) -> Result<Arc<BlockDevice>> {
    let registry = registry()?;
    let devices = registry.devices.lock();
    let mut matching = devices
        .values()
        .filter(|device| device.partition_uuid == Some(uuid));
    let device = matching.next().ok_or(Error::NotFound)?;
    if matching.next().is_some() {
        return Err(Error::AlreadyExists);
    }
    Ok(device.clone())
}

/// Removes a device and its idle partitions.
///
/// Active transfers or scans return Busy. Closing admission and checking
/// activity are one atomic operation, so a successful whole-disk removal
/// allows the driver to release its callback context as soon as we return.
pub fn unregister(device: &Arc<BlockDevice>) -> Result<()> {
    let _lifecycle = device.disk.lifecycle.lock();
    if device.header.state() == ObjState::Dead {
        return Ok(());
    }

    device
        .disk
        .activity
        .compare_exchange(0, DISK_CLOSED, Ordering::AcqRel, Ordering::Acquire)
        .map_err(|_| Error::Busy)?;
    let result = unregister_locked(device);
    if result.is_err() || device.parent.is_some() {
        device.disk.activity.store(0, Ordering::Release);
    }
    result
}

/// Removes an idle address space and its children while disk admission is closed.
fn unregister_locked(device: &Arc<BlockDevice>) -> Result<()> {
    if device.header.state() == ObjState::Dead {
        return Ok(());
    }
    if device.claims.load(Ordering::Acquire) != 0 {
        return Err(Error::Busy);
    }

    let children: Vec<_> = device
        .children
        .lock()
        .iter()
        .filter_map(Weak::upgrade)
        .collect();
    if children
        .iter()
        .any(|child| child.claims.load(Ordering::Acquire) != 0)
    {
        return Err(Error::Busy);
    }
    for child in children.into_iter().rev() {
        unregister_locked(&child)?;
    }

    device.header.set_state(ObjState::Removing);
    let node_id = device.devfs_node.lock().take();
    if let Some(node_id) = node_id
        && let Err(error) = devfs::global().and_then(|devfs| {
            devfs.remove_node(module::devfs_owner(Some(&device.disk.owner)), node_id)
        })
    {
        device.header.set_state(ObjState::Live);
        *device.devfs_node.lock() = Some(node_id);
        return Err(error.into());
    }

    registry()?.devices.lock().remove(device.name());
    device.header.poison();
    Ok(())
}

/// Rejects unload while a filesystem or an in-flight operation uses the disk.
pub(super) fn check_module_idle(module: &Arc<Module>) -> Result<()> {
    let Some(registry) = REGISTRY.get() else {
        return Ok(());
    };
    let devices = registry.devices.lock();
    if devices.values().any(|device| {
        Arc::ptr_eq(&device.disk.owner, module)
            && (device.claims.load(Ordering::Acquire) != 0
                || device.disk.activity.load(Ordering::Acquire) != 0)
    }) {
        return Err(Error::Busy);
    }
    Ok(())
}

/// Sweeps remaining disks after rollback has detached their hardware drivers.
pub fn remove_module_devices(module: &Arc<Module>) -> Result<()> {
    let Some(registry) = REGISTRY.get() else {
        return Ok(());
    };
    let roots: Vec<_> = registry
        .devices
        .lock()
        .values()
        .filter(|device| device.parent.is_none() && Arc::ptr_eq(&device.disk.owner, module))
        .cloned()
        .collect();
    for device in roots {
        unregister(&device)?;
    }
    Ok(())
}

/// Sleepable exclusion for overlapping writes on one disk.
struct WriteRanges {
    /// Exclusive hardware ranges owned by writers and flush operations.
    active: Mutex<Vec<Range<u64>>>,
    /// Wakes writers when an overlapping range is released.
    changed: Event,
}

impl WriteRanges {
    /// Creates an empty range table with its own wait event.
    fn new() -> Self {
        Self {
            active: Mutex::new(Vec::new()),
            changed: Event::new(),
        }
    }

    /// Waits for overlapping ranges to drain, then reserves this hardware range.
    fn lock(&self, range: Range<u64>) -> WriteRange<'_> {
        assert!(range.start < range.end, "empty block write range");
        let mut active = self.active.lock();
        while active.iter().any(|other| overlaps(other, &range)) {
            active = self.changed.listen().wait_releasing(active);
        }
        active.push(range.clone());
        WriteRange {
            ranges: self,
            range,
        }
    }
}

/// Tests whether two half-open hardware block ranges share any block.
fn overlaps(left: &Range<u64>, right: &Range<u64>) -> bool {
    left.start < right.end && right.start < left.end
}

/// RAII reservation that releases an exclusive write range on drop.
struct WriteRange<'a> {
    /// Shared range table that owns the reservation.
    ranges: &'a WriteRanges,
    /// Exact half-open interval to remove when this guard drops.
    range: Range<u64>,
}

impl Drop for WriteRange<'_> {
    /// Frees the reservation and wakes writers waiting for this range.
    fn drop(&mut self) {
        let mut active = self.ranges.active.lock();
        let index = active
            .iter()
            .position(|range| *range == self.range)
            .expect("block write range must remain admitted until release");
        active.swap_remove(index);
        self.ranges.changed.wake_all();
    }
}

/// Checks that the Rust callback table has the required ABI size.
const _: () = assert!(size_of::<BlockOps>() == BLOCK_OPS_SIZE);
