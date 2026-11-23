//! Direct memory access buffers.
//!
//! Drivers allocate coherent, physically contiguous buffers for hardware such
//! as storage queues and USB transfer rings. The allocator applies the device
//! address limit and a bus may translate the physical address before the
//! framework publishes the allocation.
//!
//! The allocation registry tracks which physical runs can be released. Driver
//! removal must stop hardware from using a buffer before explicit free or the
//! module teardown sweep can return its pages to the allocator.

use alloc::{sync::Arc, vec::Vec};
use core::{
    ffi::c_void,
    sync::atomic::{Ordering, fence},
};

use crate::{
    mem::{PAGE_SIZE, PhysAddr, VirtAddr, phys},
    sys::sync::{Mutex, Once},
};

use super::{
    error::{Error, Result},
    module::Module,
    tree::Device,
};

/// Allocation attribute flags.
pub mod flags {
    /// Zero the buffer before returning it.
    pub const ZERO: u32 = 1 << 0;
    /// The device cannot address memory above 32 bits.
    pub const ADDRESS32: u32 = 1 << 1;
}

/// Translates CPU physical addresses to bus addresses for one bus.
#[repr(C)]
pub struct DmaOps {
    /// Size of this table, for forward-compatible extension.
    pub size: u32,
    /// Converts a CPU physical address into a device-visible bus address.
    pub to_device: Option<unsafe extern "C" fn(context: *mut c_void, physical: u64) -> u64>,
    /// Converts a device-visible bus address back into a CPU physical address.
    pub from_device: Option<unsafe extern "C" fn(context: *mut c_void, bus: u64) -> u64>,
    /// Context passed to every operation.
    pub context: *mut c_void,
}

/// A coherent buffer shared between the CPU and a device.
pub struct DmaBuffer {
    /// CPU address in the coherent direct map.
    virt: VirtAddr,
    /// First physical frame of the run returned to the page allocator.
    physical: PhysAddr,
    /// Bus-visible address to program into the controller.
    device_address: u64,
    /// Requested usable length in bytes.
    size: usize,
    /// Page-rounded length of the allocation, including any padding.
    pages: usize,
    /// Module responsible for stopping hardware use before the buffer is released.
    owner: Option<Arc<Module>>,
}

impl DmaBuffer {
    /// Returns the CPU address of the buffer.
    pub const fn address(&self) -> VirtAddr {
        self.virt
    }

    /// Returns the address the device must be programmed with.
    pub const fn device_address(&self) -> u64 {
        self.device_address
    }

    /// Returns the usable size in bytes.
    pub const fn len(&self) -> usize {
        self.size
    }
}

/// Registry of coherent allocations that can be freed explicitly or at module teardown.
struct State {
    /// Live allocation receipts used to claim each physical run exactly once.
    buffers: Mutex<Vec<Arc<DmaBuffer>>>,
}

/// Allocation registry installed before drivers can request DMA memory.
static STATE: Once<State> = Once::new();

/// Initializes the registry of live coherent buffers.
pub(crate) fn init() {
    STATE.call_once(|| State {
        buffers: Mutex::new(Vec::new()),
    });
}

/// Returns the allocation registry or reports that it is unavailable.
fn state() -> Result<&'static State> {
    STATE.get().ok_or(Error::NotInitialized)
}

/// Returns the addressing limit that applies to `device`.
fn address_limit(device: Option<&Arc<Device>>, attributes: u32) -> u64 {
    let mut limit = device.map_or(u64::MAX, |device| device.dma_mask());
    if attributes & flags::ADDRESS32 != 0 {
        limit = limit.min(u32::MAX as u64);
    }
    limit
}

/// Applies the bus translation, if the device's bus installed one.
fn to_device_address(device: Option<&Arc<Device>>, physical: u64) -> Result<u64> {
    let Some(bus) = device.and_then(|device| device.bus()) else {
        return Ok(physical);
    };
    let address = bus.with_dma_ops(|ops| {
        // SAFETY: the bus retains this immutable table and its provider until
        // the translation returns.
        let size = unsafe { ops.cast::<u32>().read() };
        if (size as usize) < size_of::<DmaOps>() {
            return physical;
        }
        // SAFETY: the validated size covers the entire callback table.
        let table = unsafe { &*ops.cast::<DmaOps>() };
        match table.to_device {
            // SAFETY: the bus pins the provider and the table's context.
            Some(translate) => unsafe { translate(table.context, physical) },
            None => physical,
        }
    })?;
    Ok(address.unwrap_or(physical))
}

/// Allocates a coherent buffer of `size` bytes.
pub fn alloc_coherent(
    owner: Option<&Arc<Module>>,
    device: Option<&Arc<Device>>,
    size: usize,
    align: usize,
    attributes: u32,
) -> Result<Arc<DmaBuffer>> {
    if size == 0 {
        return Err(Error::InvalidArgument);
    }

    let state = state()?;
    let pages = (size as u64).div_ceil(PAGE_SIZE) as usize;
    let align_pages = align
        .div_ceil(PAGE_SIZE as usize)
        .max(1)
        .next_power_of_two();
    let limit = address_limit(device, attributes);

    let first = phys::alloc_contiguous(phys::PageUse::KernelHeap, pages, align_pages, limit)
        .ok_or(Error::OutOfMemory)?;
    let physical = first.paddr();

    let device_address = match to_device_address(device, physical.as_u64()) {
        Ok(address) => address,
        Err(error) => {
            // SAFETY: the run belongs exclusively to this unpublished buffer.
            unsafe { phys::free_contiguous(first, pages) };
            return Err(error);
        }
    };
    let virt = crate::mem::phys_to_virt(physical);

    if attributes & flags::ZERO != 0 {
        // SAFETY: the run was just allocated exclusively to this buffer and the
        // direct map covers every usable frame.
        unsafe {
            core::ptr::write_bytes(virt.as_mut_ptr::<u8>(), 0, pages * PAGE_SIZE as usize);
        }
    }

    let buffer = Arc::new(DmaBuffer {
        virt,
        physical,
        device_address,
        size,
        pages,
        owner: owner.cloned(),
    });
    state.buffers.lock().push(buffer.clone());
    Ok(buffer)
}

/// Releases a coherent buffer.
///
/// The caller must stop device access first. This returns the physical pages
/// to the allocator even if a caller still holds a handle.
pub fn free_coherent(buffer: &Arc<DmaBuffer>) -> Result<()> {
    let state = state()?;
    let removed = {
        let mut buffers = state.buffers.lock();
        let position = buffers
            .iter()
            .position(|entry| Arc::ptr_eq(entry, buffer))
            .ok_or(Error::NotFound)?;
        buffers.remove(position)
    };

    release(&removed);
    Ok(())
}

/// Returns a removed buffer's contiguous run to the physical page allocator.
fn release(buffer: &Arc<DmaBuffer>) {
    let Some(first) = phys::phys_to_page(buffer.physical) else {
        return;
    };
    // SAFETY: removing the registration claims the run for exactly one caller.
    // The driver must have stopped CPU and device access before release.
    unsafe { phys::free_contiguous(first, buffer.pages) };
}

/// Maps an existing kernel buffer for device access.
///
/// The direct map is coherent on both supported architectures, so this resolves
/// the bus address without copying. It fails when the buffer does not satisfy
/// the device's addressing limit, which is where a bounce buffer or an IOMMU
/// mapping would be introduced.
pub fn map_single(
    device: Option<&Arc<Device>>,
    address: VirtAddr,
    size: usize,
    _direction: u32,
) -> Result<u64> {
    if size == 0 {
        return Err(Error::InvalidArgument);
    }

    let physical = crate::mem::virt_to_phys_hhdm(address).ok_or(Error::InvalidArgument)?;
    let limit = address_limit(device, 0);
    let end = physical
        .as_u64()
        .checked_add(size as u64 - 1)
        .ok_or(Error::InvalidArgument)?;
    if end > limit {
        return Err(Error::Unsupported);
    }

    to_device_address(device, physical.as_u64())
}

/// Releases a mapping created by [`map_single`]. Direct-map translations hold
/// no resources that require explicit release.
pub fn unmap_single(_device: Option<&Arc<Device>>, _address: u64, _size: usize, _direction: u32) {}

/// Orders CPU and device views of a buffer.
///
/// Both supported architectures keep the direct map coherent with device
/// traffic, so only a compiler and memory barrier is required.
pub fn sync(_address: VirtAddr, _size: usize, _direction: u32) {
    fence(Ordering::SeqCst);
}

/// Reclaims a module's remaining coherent runs after its devices have been detached.
pub(super) fn remove_module_buffers(module: &Arc<Module>) {
    let Ok(state) = state() else {
        return;
    };
    let owned: Vec<Arc<DmaBuffer>> = {
        let mut buffers = state.buffers.lock();
        let mut owned = Vec::new();
        buffers.retain(|buffer| {
            let matches = buffer
                .owner
                .as_ref()
                .is_some_and(|owner| Arc::ptr_eq(owner, module));
            if matches {
                owned.push(buffer.clone());
            }
            !matches
        });
        owned
    };

    for buffer in owned {
        release(&buffer);
    }
}
