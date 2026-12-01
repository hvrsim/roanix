//! Retained directory-entry paths for open descriptions.
//!
//! Entries distinguish hard links and retain their ancestors after unlink.
//! The index owns only weak references. Namespace mutations update entries
//! after backend success, while the topology gate excludes open registration.
//! Never release the last strong entry reference while holding INDEX.

use super::{Error, Result, path, vfs::MountId, vnode::VnodeKey};
use crate::sys::sync::{Mutex, Once};
use alloc::{
    collections::BTreeMap,
    sync::{Arc, Weak},
    vec::Vec,
};

#[derive(Clone, PartialEq, Eq, PartialOrd, Ord)]
/// Identifies one retained name in a specific mount and directory.
pub(super) struct Key {
    mount: MountId,
    parent: VnodeKey,
    name: Arc<[u8]>,
}

impl Key {
    /// Copies the name so the key can outlive pathname traversal.
    pub fn new(mount: MountId, parent: VnodeKey, name: &[u8]) -> Self {
        Self {
            mount,
            parent,
            name: Arc::from(name),
        }
    }
}

/// Current parent, name, and deletion state of a retained location.
struct State {
    parent: Option<Arc<Location>>,
    key: Option<Key>,
    deleted: bool,
}

/// A retained directory entry with a strong reference to its parent.
pub(super) struct Location {
    child: Option<VnodeKey>,
    state: Mutex<State>,
}
static INDEX: Once<Mutex<BTreeMap<Key, Weak<Location>>>> = Once::new();
static ROOT: Once<Arc<Location>> = Once::new();

/// Returns the lazily initialized weak index of live locations.
fn index() -> &'static Mutex<BTreeMap<Key, Weak<Location>>> {
    INDEX.call_once(|| Mutex::new(BTreeMap::new()))
}

/// Returns the unnamed anchor shared by namespace roots.
pub(super) fn root() -> Arc<Location> {
    ROOT.call_once(|| {
        Arc::new(Location {
            child: None,
            state: Mutex::new(State {
                parent: None,
                key: None,
                deleted: false,
            }),
        })
    })
    .clone()
}

/// Pins the indexed location if it still has a live owner.
pub(super) fn find(key: &Key) -> Option<Arc<Location>> {
    index().lock().get(key).and_then(Weak::upgrade)
}

/// Reuses a location for the same child or retires the old indexed entry.
pub(super) fn retain(parent: Arc<Location>, key: Key, child: VnodeKey) -> Arc<Location> {
    if let Some(existing) = find(&key)
        && existing.child == Some(child)
    {
        return existing;
    }

    // Allocate before taking the index. Retired entries are dropped after it.
    let prepared = Arc::new(Location {
        child: Some(child),
        state: Mutex::new(State {
            parent: Some(parent),
            key: Some(key.clone()),
            deleted: false,
        }),
    });
    let previous;
    {
        let mut entries = index().lock();
        previous = entries.get(&key).and_then(Weak::upgrade);

        if let Some(previous) = &previous {
            if previous.child == Some(child) {
                return previous.clone();
            }

            // Dynamic filesystems can recycle a name without a VFS unlink.
            previous.state.lock().deleted = true;
        }
        entries.insert(key, Arc::downgrade(&prepared));
    }
    prepared
}

impl Location {
    /// Pins the recorded parent without consulting the backing filesystem.
    pub fn parent(&self) -> Option<Arc<Self>> {
        self.state.lock().parent.clone()
    }

    /// Sends a named event to watchers of the directory containing this entry.
    pub fn notify_parent(&self, mask: u32) {
        let state = self.state.lock();
        if !state.deleted
            && let Some(key) = &state.key
        {
            crate::proc::inotify::notify(key.parent, mask, 0, Some(&key.name));
        }
    }

    /// Renders the current absolute path, optionally allowing deleted entries.
    ///
    /// The caller holds the topology gate throughout the snapshot.
    pub fn path(self: &Arc<Self>, allow_deleted: bool) -> Result<Vec<u8>> {
        let mut current = self.clone();
        let mut names = Vec::new();
        let mut bytes = 0usize;
        let mut deleted = false;

        loop {
            let (parent, name) = {
                let state = current.state.lock();

                if state.deleted && !allow_deleted {
                    return Err(Error::NotFound);
                }
                deleted |= state.deleted;
                (
                    state.parent.clone(),
                    state.key.as_ref().map(|key| key.name.clone()),
                )
            };

            if let Some(name) = name {
                bytes = bytes
                    .checked_add(name.len() + 1)
                    .ok_or(Error::NameTooLong)?;
                if bytes > path::MAX_PATH_LEN {
                    return Err(Error::NameTooLong);
                }
                names.push(name);
            }

            match parent {
                Some(parent) => current = parent,
                None => break,
            }
        }

        let mut output = Vec::new();
        output
            .try_reserve_exact(bytes.max(1) + if deleted { 10 } else { 0 })
            .map_err(|_| Error::OutOfMemory)?;
        output.push(b'/');

        for name in names.iter().rev() {
            if output.len() > 1 {
                output.push(b'/');
            }
            output.extend_from_slice(name);
        }

        if deleted {
            output.extend_from_slice(b" (deleted)");
        }

        Ok(output)
    }

    /// Marks this location deleted and withdraws its index entry.
    pub fn unlink(&self) {
        let mut entries = index().lock();
        let mut state = self.state.lock();
        state.deleted = true;

        if let Some(key) = &state.key {
            entries.remove(key);
        }
    }

    /// Moves the retained location and publishes its new key under the index lock.
    pub fn rename(self: &Arc<Self>, parent: Arc<Self>, key: Key) {
        let next = State {
            parent: Some(parent),
            key: Some(key.clone()),
            deleted: false,
        };

        let previous;
        {
            let mut entries = index().lock();
            let mut state = self.state.lock();

            if let Some(old) = &state.key {
                entries.remove(old);
            }
            previous = core::mem::replace(&mut *state, next);
            entries.insert(key, Arc::downgrade(self));
        }

        drop(previous);
    }
}

impl Drop for Location {
    /// Removes the weak index entry and releases uniquely owned ancestors iteratively.
    fn drop(&mut self) {
        let key = self.state.get_mut().key.clone();

        if let Some(key) = key {
            let mut entries = index().lock();

            if entries
                .get(&key)
                .is_some_and(|entry| core::ptr::eq(entry.as_ptr(), self))
            {
                entries.remove(&key);
            }
        }

        // Deep paths must not recursively destroy their entire ancestor chain
        // on the small kernel stack. Shared ancestors stop this walk.
        let mut parent = self.state.get_mut().parent.take();

        while let Some(entry) = parent {
            let Some(mut entry) = Arc::into_inner(entry) else {
                break;
            };
            parent = entry.state.get_mut().parent.take();
        }
    }
}
