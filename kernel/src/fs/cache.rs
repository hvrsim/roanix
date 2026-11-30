//! Weak vnode identity index. Construction runs outside the index lock.

use super::Result;
use crate::sys::sync::Mutex;
use alloc::{
    collections::BTreeMap,
    sync::{Arc, Weak},
};

/// Non-owning index of active objects by mount-local identity.
pub(super) struct IdentityCache<T> {
    state: Mutex<State<T>>,
}

/// Weak entries and the insertion count before the next sweep.
struct State<T> {
    objects: BTreeMap<u64, Weak<T>>,
    until_sweep: usize,
}

impl<T> IdentityCache<T> {
    /// Creates an empty index without allocating.
    pub const fn new() -> Self {
        Self {
            state: Mutex::new(State {
                objects: BTreeMap::new(),
                until_sweep: 64,
            }),
        }
    }

    /// Returns the live object or constructs a candidate outside the index lock.
    ///
    /// If another caller publishes first, its object wins.
    pub fn get_or_create(
        &self,
        key: u64,
        create: impl FnOnce() -> Result<Arc<T>>,
    ) -> Result<Arc<T>> {
        if let Some(object) = self.state.lock().objects.get(&key).and_then(Weak::upgrade) {
            return Ok(object);
        }

        let candidate = create()?;
        let mut state = self.state.lock();

        // Another opener may have published while our pager was constructed.
        if let Some(object) = state.objects.get(&key).and_then(Weak::upgrade) {
            return Ok(object);
        }
        state.until_sweep -= 1;

        if state.until_sweep == 0 {
            state.objects.retain(|_, object| object.strong_count() != 0);

            // Scanning N live identities every 64 insertions makes sustained
            // opens quadratic. Scale the interval with the surviving index,
            // amortizing sweep work while still collecting transient entries.
            state.until_sweep = state.objects.len().max(64);
        }
        state.objects.insert(key, Arc::downgrade(&candidate));

        Ok(candidate)
    }
}
