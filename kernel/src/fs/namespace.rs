//! Mount topology and directory mutation interlock.
//!
//! Opens, working-directory registration, and independent creators share the
//! gate during pathname resolution and publication. Unlink and rename take it
//! exclusively so retained paths change together with the backend. Mount and
//! unmount also take it exclusively before resolving their target.
//!
//! Acquire the topology gate before the mount table or backend directory locks.
//! Release the mount table lock before invoking backend callbacks. Ordinary
//! lookups and file I/O can run without the gate. A queued writer excludes new
//! readers, so acquiring the gate recursively can deadlock.

use crate::sys::sync::{ReadGuard, RwLock, WriteGuard};

static OPERATIONS: RwLock<()> = RwLock::new(());

/// Allows independent creation and open registration while excluding topology changes.
pub(super) fn mutation() -> ReadGuard<'static, ()> {
    OPERATIONS.read()
}

/// Excludes mutations and registrations while changing the namespace topology.
pub(super) fn topology() -> WriteGuard<'static, ()> {
    OPERATIONS.write()
}
