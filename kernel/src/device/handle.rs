//! Opaque identities with counted, IRQ-safe lookups and serialized publication.
//!
//! Thread readers retain values. IRQ readers borrow under a short IRQ lock.
//! Writers allocate a replacement map in sleepable context. No lookup ever
//! dereferences a caller-supplied address, and retired identities are not reused.

use alloc::{collections::BTreeMap, sync::Arc};

use crate::sys::{context, smp::IrqSpinLock, sync::Mutex};

/// Publishes immutable handle maps so readers can look up identities under a short IRQ lock.
pub(super) struct HandleTable<T: Clone> {
    /// Serializes read-modify-publish operations in sleepable context.
    writer: Mutex<()>,
    /// Current immutable map, with borrowed IRQ operations protected by this lock.
    entries: IrqSpinLock<Arc<BTreeMap<usize, T>>>,
}

impl<T: Clone> HandleTable<T> {
    /// Creates a table with an empty published map.
    pub(super) fn new() -> Self {
        Self {
            writer: Mutex::new(()),
            entries: IrqSpinLock::new(Arc::new(BTreeMap::new())),
        }
    }

    /// Retains the current map so a writer can copy it outside the IRQ lock.
    fn snapshot(&self) -> Arc<BTreeMap<usize, T>> {
        self.entries.lock().clone()
    }

    /// Counted lookups are thread-only: the final cloned value may run a
    /// destructor. IRQ callers use `with` and leave ownership in the table.
    pub(super) fn get(&self, id: usize) -> Option<T> {
        context::assert_sleepable("handle: retain");
        self.entries.lock().get(&id).cloned()
    }

    /// Returns the identities visible in one thread-context snapshot.
    pub(super) fn keys(&self) -> alloc::vec::Vec<usize> {
        context::assert_sleepable("handle: enumerate");
        self.snapshot().keys().copied().collect()
    }

    /// Performs a nonblocking operation while publication retains storage.
    /// The callback must not allocate, sleep, or reenter this table.
    pub(super) fn with<R>(&self, id: usize, action: impl FnOnce(&T) -> R) -> Option<R> {
        let entries = self.entries.lock();
        entries.get(&id).map(action)
    }

    /// Publishes a value under an identity, replacing any existing value.
    pub(super) fn insert(&self, id: usize, value: T) {
        let _writer = self.writer.lock();
        let mut entries = (*self.snapshot()).clone();
        entries.insert(id, value);
        self.publish(entries);
    }

    /// Publishes an identity only if it is absent and still eligible.
    pub(super) fn insert_if(&self, id: usize, value: T, eligible: impl FnOnce() -> bool) {
        let _writer = self.writer.lock();
        let snapshot = self.snapshot();
        if snapshot.contains_key(&id) || !eligible() {
            return;
        }
        let mut entries = (*snapshot).clone();
        entries.insert(id, value);
        self.publish(entries);
    }

    /// Withdraws the identity and returns its value if it was present.
    pub(super) fn remove(&self, id: usize) -> Option<T> {
        let _writer = self.writer.lock();
        let snapshot = self.snapshot();
        if !snapshot.contains_key(&id) {
            return None;
        }
        let mut entries = (*snapshot).clone();
        let removed = entries.remove(&id);
        self.publish(entries);
        removed
    }

    /// Publishes a map containing only the entries accepted by the predicate.
    pub(super) fn retain(&self, mut keep: impl FnMut(usize, &T) -> bool) {
        let _writer = self.writer.lock();
        let mut entries = (*self.snapshot()).clone();
        entries.retain(|id, value| keep(*id, value));
        self.publish(entries);
    }

    /// Swaps in a completed map and releases the previous map outside the IRQ lock.
    fn publish(&self, entries: BTreeMap<usize, T>) {
        let replacement = Arc::new(entries);
        let previous = core::mem::replace(&mut *self.entries.lock(), replacement);
        // Map destruction can free allocations. Keep it outside the IRQ guard.
        drop(previous);
    }
}
