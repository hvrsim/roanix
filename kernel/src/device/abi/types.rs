//! Shared C ABI types and helpers.

use alloc::{collections::BTreeMap, sync::Arc, vec::Vec};
use core::{
    any::Any,
    ffi::{c_char, c_void},
    slice, str,
};

use crate::sys::sync::Mutex;

use super::super::{
    error::{Error, Result},
    module::{Module, ModuleId},
    obj::allocate_identity,
};

/// Incompatible ABI generation. A module built against a different major
/// version is rejected.
pub const ABI_MAJOR: u16 = 2;

/// Longest string accepted across the boundary.
pub const MAX_STRING: usize = 4096;

/// Describes a module image to the framework.
#[repr(C)]
pub struct ModuleDef {
    /// Size of this record.
    pub size: u32,
    /// Incompatible ABI generation the module was built against.
    pub abi_major: u16,
    /// Reserved for future descriptor flags and required to be zero.
    pub abi_reserved: u16,
    /// Reserved for future use and required to be zero.
    pub flags: u32,
    /// Module name, unique among loaded modules.
    pub name: *const c_char,
    /// Optional human-readable description.
    pub description: *const c_char,
    /// Required initialization callback.
    pub init: Option<unsafe extern "C" fn(module: *const c_void) -> i32>,
    /// Optional teardown callback.
    pub exit: Option<unsafe extern "C" fn(module: *const c_void)>,
}

/// A module image's entry point.
///
/// The kernel calls this once after resolving every versioned import, then uses
/// the returned descriptor to load the module. The argument is reserved and
/// currently null.
pub type ModuleEntryFn = unsafe extern "C" fn(reserved: *const c_void) -> *const ModuleDef;

/// Borrows a NUL-terminated string supplied by a module.
///
/// # Safety
///
/// `pointer` must be null or address a NUL-terminated byte string that stays
/// valid for the duration of the call.
pub unsafe fn borrow_str<'a>(pointer: *const c_char) -> Result<&'a str> {
    if pointer.is_null() {
        return Err(Error::InvalidArgument);
    }
    let mut length = 0usize;
    while length < MAX_STRING {
        // SAFETY: the caller guarantees the string is NUL-terminated within
        // `MAX_STRING` bytes, so this read stays inside the allocation.
        if unsafe { *pointer.add(length) } == 0 {
            break;
        }
        length += 1;
    }
    if length == MAX_STRING {
        return Err(Error::InvalidArgument);
    }
    // SAFETY: `length` bytes before the terminator are readable.
    let bytes = unsafe { slice::from_raw_parts(pointer.cast::<u8>(), length) };
    str::from_utf8(bytes).map_err(|_| Error::InvalidArgument)
}

/// Borrows an optional NUL-terminated string.
///
/// # Safety
///
/// The same requirements as [`borrow_str`] apply when `pointer` is non-null.
pub unsafe fn borrow_opt_str<'a>(pointer: *const c_char) -> Result<Option<&'a str>> {
    if pointer.is_null() {
        return Ok(None);
    }
    // SAFETY: forwarded from this function's caller.
    unsafe { borrow_str(pointer) }.map(Some)
}

/// Borrows a caller-supplied slice.
///
/// # Safety
///
/// `pointer` must address `count` readable elements for the duration of the
/// call, or `count` must be zero.
pub unsafe fn borrow_slice<'a, T>(pointer: *const T, count: usize) -> Result<&'a [T]> {
    if count == 0 {
        return Ok(&[]);
    }
    if pointer.is_null() {
        return Err(Error::InvalidArgument);
    }
    // SAFETY: forwarded from this function's caller.
    Ok(unsafe { slice::from_raw_parts(pointer, count) })
}

/// Writes `value` through a caller-supplied output pointer.
///
/// # Safety
///
/// `pointer` must be null or address writable storage of the right type.
pub unsafe fn write_out<T>(pointer: *mut T, value: T) {
    if pointer.is_null() {
        return;
    }
    // SAFETY: forwarded from this function's caller.
    unsafe { pointer.write(value) };
}

/// Copies `source` into a caller buffer and reports the full length.
///
/// # Safety
///
/// `buffer` must address `capacity` writable bytes, and `written` must be null
/// or address writable storage.
pub unsafe fn copy_out(
    source: &[u8],
    buffer: *mut u8,
    capacity: usize,
    written: *mut usize,
) -> Result<()> {
    // SAFETY: forwarded from this function's caller.
    unsafe { write_out(written, source.len()) };
    if buffer.is_null() || capacity == 0 {
        return if source.is_empty() {
            Ok(())
        } else {
            Err(Error::BufferTooSmall)
        };
    }
    if source.len() > capacity {
        return Err(Error::BufferTooSmall);
    }
    // SAFETY: the caller guarantees `capacity` writable bytes and the length
    // was just checked against it.
    unsafe { core::ptr::copy_nonoverlapping(source.as_ptr(), buffer, source.len()) };
    Ok(())
}

/// A typed receipt and the module whose rollback may revoke it.
struct Receipt {
    /// Module identity used for rollback without retaining the module itself.
    owner: Option<ModuleId>,
    /// Counted resource whose concrete type is checked when the receipt is used.
    value: Arc<dyn Any + Send + Sync>,
}

/// Registry of owned resources that ABI handles may retain or consume.
static RECEIPTS: Mutex<BTreeMap<usize, Receipt>> = Mutex::new(BTreeMap::new());

/// Publishes a non-dereferenceable identity for a counted resource.
/// The caller holds the owner's admission guard through publication.
pub fn receipt<T: Any + Send + Sync>(owner: Option<&Arc<Module>>, value: Arc<T>) -> *mut c_void {
    let id = allocate_identity() as usize;
    RECEIPTS.lock().insert(
        id,
        Receipt {
            owner: owner.map(|module| module.id()),
            value,
        },
    );
    id as *mut c_void
}

/// Retains a resource through a thread-context ABI operation.
pub fn borrow_receipt<T: Any + Send + Sync>(handle: *mut c_void) -> Result<Arc<T>> {
    if handle.is_null() {
        return Err(Error::InvalidArgument);
    }
    let value = RECEIPTS
        .lock()
        .get(&(handle as usize))
        .map(|receipt| receipt.value.clone())
        .ok_or(Error::NotFound)?;
    value.downcast().map_err(|_| Error::WrongKind)
}

/// Consumes the receipt once while keeping the returned resource alive.
pub fn claim_receipt<T: Any + Send + Sync>(handle: *mut c_void) -> Result<Arc<T>> {
    if handle.is_null() {
        return Err(Error::InvalidArgument);
    }
    let id = handle as usize;
    let value = {
        let mut receipts = RECEIPTS.lock();
        let receipt = receipts.get(&id).ok_or(Error::NotFound)?;
        if !receipt.value.is::<T>() {
            return Err(Error::WrongKind);
        }
        receipts
            .remove(&id)
            .expect("checked receipt disappeared")
            .value
    };
    value.downcast().map_err(|_| Error::WrongKind)
}

/// Revokes receipts of the selected kinds for a module being torn down.
///
/// The selector runs under the registry lock and must avoid reentry.
/// Destructors run after the lock is released because they may call the ABI.
pub fn remove_module_receipts(module: &Arc<Module>, select: impl Fn(&dyn Any) -> bool) {
    let id = module.id();
    let removed: Vec<_> = RECEIPTS
        .lock()
        .extract_if(.., |_, receipt| {
            receipt.owner == Some(id) && select(receipt.value.as_ref())
        })
        .collect();
    // Resource destruction can invoke a driver's final callback.
    drop(removed);
}
