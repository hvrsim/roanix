//! Typed lookup and revocation for opaque driver handles.
//!
//! A handle is a unique numeric identity. The table retains the object while
//! the identity is published, and lookups type-check it through Rust's `Any`.

use alloc::sync::Arc;
use core::{
    any::Any,
    ffi::c_void,
    sync::atomic::{AtomicU32, AtomicU64, Ordering},
};

use crate::sys::sync::Once;

use super::{
    error::{Error, Result},
    handle::HandleTable,
};

/// Lifecycle state shared by objects with driver handles.
#[repr(u32)]
#[derive(Copy, Clone, Debug, Eq, PartialEq)]
pub enum ObjState {
    /// The object is available for ordinary operations.
    Live = 0,
    /// The object remains available for cleanup.
    Removing = 1,
    /// The object can no longer be reached by its handle.
    Dead = 2,
}

/// Next identity available to either an object or an ABI receipt.
static NEXT_ID: AtomicU64 = AtomicU64::new(1);
/// Type-erased object references indexed by opaque driver identities.
static HANDLES: Once<HandleTable<Arc<dyn Any + Send + Sync>>> = Once::new();

/// Returns a unique identity shared by framework handles and ABI receipts.
pub(super) fn allocate_identity() -> u64 {
    NEXT_ID
        .try_update(Ordering::Relaxed, Ordering::Relaxed, |id| id.checked_add(1))
        .expect("driver identities exhausted")
}

/// Initializes the handle table before any framework object is published.
pub(super) fn init() {
    HANDLES.call_once(HandleTable::new);
}

/// Identity and lifecycle of one framework object.
pub struct ObjHeader {
    /// Unique identity shared by all handles for this object.
    id: u64,
    /// Lifecycle state observed by handle lookups and cleanup callers.
    state: AtomicU32,
}

impl ObjHeader {
    /// Assigns a unique identity to a newly created object.
    pub(crate) fn new() -> Self {
        Self {
            id: allocate_identity(),
            state: AtomicU32::new(ObjState::Live as u32),
        }
    }

    /// Returns the stable numeric identity.
    pub const fn id(&self) -> u64 {
        self.id
    }

    /// Returns the current lifecycle state.
    pub fn state(&self) -> ObjState {
        match self.state.load(Ordering::Acquire) {
            0 => ObjState::Live,
            1 => ObjState::Removing,
            _ => ObjState::Dead,
        }
    }

    /// Records a lifecycle transition.
    pub fn set_state(&self, state: ObjState) {
        self.state.store(state as u32, Ordering::Release);
    }

    /// Prevents future lookups through the handle.
    pub fn poison(&self) {
        self.set_state(ObjState::Dead);
        if let Some(handles) = HANDLES.get() {
            handles.remove(self.id as usize);
        }
    }
}

/// An object accessible through an opaque driver handle.
pub trait Object: Any + Send + Sync {
    /// Returns this object's identity and lifecycle.
    fn header(&self) -> &ObjHeader;
}

/// Resolves an opaque identity and retains the object for the operation.
/// Stale or fabricated identities are rejected without accessing caller memory.
pub fn upgrade<T: Object>(handle: *const c_void) -> Result<Arc<T>> {
    let object = HANDLES
        .get()
        .ok_or(Error::NotInitialized)?
        .get(handle as usize)
        .ok_or(Error::NoDevice)?;
    let object = object.downcast::<T>().map_err(|_| Error::WrongKind)?;
    if object.header().state() == ObjState::Dead {
        return Err(Error::NoDevice);
    }
    Ok(object)
}

/// Borrows an object for an IRQ-safe, nonblocking scalar operation. The caller
/// must not return borrowed Rust references or reenter handle lookup in `action`.
pub fn with<T: Object, R>(handle: *const c_void, action: impl FnOnce(&T) -> R) -> Result<R> {
    HANDLES
        .get()
        .ok_or(Error::NotInitialized)?
        .with(handle as usize, |object| {
            let object = object.downcast_ref::<T>().ok_or(Error::WrongKind)?;
            if object.header().state() == ObjState::Dead {
                return Err(Error::NoDevice);
            }
            Ok(action(object))
        })
        .ok_or(Error::NoDevice)?
}

/// Returns a non-dereferenceable identity for a live framework object.
pub fn handle<T: Object>(object: &Arc<T>) -> *const c_void {
    let id = object.header().id() as usize;
    let handles = HANDLES.get().expect("driver object table initialized");
    if handles.get(id).is_none() {
        let erased: Arc<dyn Any + Send + Sync> = object.clone();
        handles.insert_if(id, erased, || object.header().state() != ObjState::Dead);
    }
    id as *const c_void
}

/// Declares a framework object type with an embedded header.
macro_rules! framework_object {
    ($type:ty) => {
        impl $crate::device::obj::Object for $type {
            /// Borrows the header embedded by the framework object's definition.
            fn header(&self) -> &$crate::device::obj::ObjHeader {
                &self.header
            }
        }
    };
}

pub(crate) use framework_object;
