//! Shared, address-keyed waiter storage for sleeping synchronization.
//!
//! Buckets contain pinned registrations, not heap-allocated queues. All queue
//! operations match the complete key, so hash collisions only add contention.
//! Primitive state must be rechecked while its queue is locked. Scheduler wakes
//! happen after unlocking. The scheduler's sequence handshake closes the gap
//! between publishing a waiter and actually leaving the CPU.
//!
//! Event, completion, and predicate waits keep their registrations pinned
//! until every source has been unlinked. The winner claims responsibility
//! for delivering the wake. The waiter consumes that wake before returning.

use alloc::vec::Vec;
use core::{
    ptr,
    sync::atomic::{AtomicPtr, AtomicUsize, Ordering},
};

use intrusive_collections::{LinkedList, LinkedListLink, UnsafeRef, intrusive_adapter};

use super::{
    context, sched,
    smp::{self, IrqSpinLock, IrqSpinLockGuard},
    thread::Thread,
};
use crate::arch;

const BUCKETS: usize = 256;
static TABLE: [IrqSpinLock<Bucket>; BUCKETS] = [const { IrqSpinLock::new(Bucket(None)) }; BUCKETS];

/// Lazily initialized list of registrations for keys that hash to a slot.
struct Bucket(Option<List>);
// SAFETY: intrusive links and payloads are only accessed with this bucket locked.
unsafe impl Send for Bucket {}

type List = LinkedList<NodeAdapter>;
intrusive_adapter!(NodeAdapter = UnsafeRef<Node>: Node { link: LinkedListLink });

/// One registration. Its key and payload remain immutable while queued.
pub(crate) struct Node {
    link: LinkedListLink,
    key: usize,
    /// Primitive-specific pinned state, interpreted only by the key's owner.
    pub(crate) data: *const (),
    /// Primitive-specific discriminator, such as a wait-any index.
    pub(crate) token: usize,
}

impl Node {
    /// Creates an unlinked registration for the primitive identified by `key`.
    pub(crate) fn new(key: usize, data: *const (), token: usize) -> Self {
        Self {
            link: LinkedListLink::new(),
            key,
            data,
            token,
        }
    }
}

/// Snapshot taken while the bucket protects registration storage.
pub(crate) struct Selected {
    pub(crate) data: *const (),
    pub(crate) token: usize,
}

/// Exclusive access to registrations for one key, with local IRQs masked.
pub(crate) struct Queue<'a> {
    key: usize,
    bucket: IrqSpinLockGuard<'a, Bucket>,
}

/// Locks the bucket and selects the queue for a particular key.
pub(crate) fn queue(key: usize) -> Queue<'static> {
    // Mix aligned object addresses before selecting a power-of-two bucket.
    let mixed = key ^ (key >> 8) ^ (key >> 16);
    let mut bucket = TABLE[mixed & (BUCKETS - 1)].lock();
    bucket.0.get_or_insert_with(|| List::new(NodeAdapter::NEW));
    Queue { key, bucket }
}

impl Queue<'_> {
    /// Returns whether this key has any waiters, ignoring colliding keys.
    pub(crate) fn is_empty(&self) -> bool {
        !self
            .bucket
            .0
            .as_ref()
            .unwrap()
            .iter()
            .any(|node| node.key == self.key)
    }

    /// # Safety
    /// `node` and its payload must remain pinned and live until removed under
    /// this same key. Its key must identify a live, immovable primitive.
    pub(crate) unsafe fn push(&mut self, node: &Node) {
        assert_eq!(node.key, self.key);
        // SAFETY: the caller guarantees pinning and lifetime through removal.
        self.bucket
            .0
            .as_mut()
            .unwrap()
            .push_back(unsafe { UnsafeRef::from_raw(node) });
    }

    /// Removes the oldest matching registration. Inspect it before unlocking.
    pub(crate) fn pop(&mut self) -> Option<Selected> {
        let mut cursor = self.bucket.0.as_mut().unwrap().front_mut();
        while let Some(node) = cursor.get() {
            if node.key == self.key {
                return cursor.remove().map(|node| Selected {
                    data: node.data,
                    token: node.token,
                });
            }
            cursor.move_next();
        }
        None
    }

    /// Unlinks a registration if another path has yet to select it.
    pub(crate) fn remove(&mut self, node: &Node) -> bool {
        assert_eq!(node.key, self.key);
        if !node.link.is_linked() {
            return false;
        }
        // SAFETY: a linked node for this key belongs to this locked bucket.
        // The enqueue contract keeps it pinned until this removal.
        unsafe {
            self.bucket
                .0
                .as_mut()
                .unwrap()
                .cursor_mut_from_ptr(node)
                .remove();
        }
        true
    }

    /// Visits only registrations for this queue's key while holding its bucket.
    pub(crate) fn for_each(&self, mut visit: impl FnMut(&Node)) {
        for node in self
            .bucket
            .0
            .as_ref()
            .unwrap()
            .iter()
            .filter(|node| node.key == self.key)
        {
            visit(node);
        }
    }

    /// Returns whether local IRQs were enabled when the bucket was locked.
    pub(crate) fn irqs_were_enabled(&self) -> bool {
        self.bucket.irqs_were_enabled()
    }

    /// Releases the bucket and transfers IRQ restoration to the caller.
    pub(crate) fn unlock_keep_irqs_disabled(self) -> bool {
        self.bucket.unlock_keep_irqs_disabled()
    }
}

const NO_WINNER: usize = usize::MAX;
pub(crate) const INLINE_WAITERS: usize = 8;

/// Atomic state operations performed under a parking bucket.
///
/// Methods must not allocate, block, or acquire locks.
///
/// # Safety
/// The key must uniquely identify this source's live, immovable state.
/// Registrations under that key must come from the wait functions, which use
/// pinned WaitGroups. The source and its key must outlive every registration.
pub(crate) unsafe trait WaitSource: Sync {
    /// Returns the stable identity used to find this source's parking bucket.
    fn key(&self) -> usize;
    /// Checks whether the captured ticket still requires a wait.
    fn should_wait(&self, ticket: u64) -> bool;
    /// Publish/clear the hint under the bucket, preserving notification state.
    /// Publication must be an acquire/release RMW paired with notification.
    fn set_queued(&self, queued: bool);
}

/// Borrowed wait source and the notification ticket captured for it.
#[derive(Clone, Copy)]
pub(crate) struct Entry<'a> {
    pub(crate) source: &'a dyn WaitSource,
    pub(crate) ticket: u64,
}

/// Shared state for all registrations made by one wait operation.
struct WaitGroup {
    thread: *mut Thread,
    park_seq: u64,
    winner: AtomicUsize,
    wake_next: AtomicPtr<WaitGroup>,
}

/// A live thread and its uniquely claimed park sequence.
#[derive(Copy, Clone)]
struct WakeTarget {
    thread: *mut Thread,
    park_seq: u64,
}

/// Intrusive batch of claims to deliver after unlocking the bucket.
struct WakeBatch {
    head: *mut WaitGroup,
    tail: *mut WaitGroup,
    count: usize,
}

impl WaitGroup {
    fn new(thread: *mut Thread, park_seq: u64) -> Self {
        Self {
            thread,
            park_seq,
            winner: AtomicUsize::new(NO_WINNER),
            wake_next: AtomicPtr::new(ptr::null_mut()),
        }
    }

    /// Selects exactly one source as the winner of the wait.
    fn try_claim(&self, index: usize) -> bool {
        self.winner
            .compare_exchange(NO_WINNER, index, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
    }

    fn winner(&self) -> Option<usize> {
        match self.winner.load(Ordering::Acquire) {
            NO_WINNER => None,
            index => Some(index),
        }
    }

    fn target(&self) -> WakeTarget {
        WakeTarget {
            thread: self.thread,
            park_seq: self.park_seq,
        }
    }
}

impl WakeTarget {
    fn wake(self) {
        assert!(
            sched::wake(self.thread, self.park_seq),
            "parking: claimed waiter had a stale park sequence"
        );
    }
}

impl WakeBatch {
    const fn new() -> Self {
        Self {
            head: ptr::null_mut(),
            tail: ptr::null_mut(),
            count: 0,
        }
    }

    fn push(&mut self, group: *mut WaitGroup) {
        // SAFETY: a successfully claimed wait group remains pinned until this
        // batch invokes its matching scheduler wake.
        let group_ref = unsafe { &*group };
        group_ref
            .wake_next
            .store(ptr::null_mut(), Ordering::Relaxed);

        if self.tail.is_null() {
            self.head = group;
        } else {
            // SAFETY: `tail` is a previously claimed group in this batch and
            // remains live until the batch reaches it.
            unsafe { &*self.tail }
                .wake_next
                .store(group, Ordering::Relaxed);
        }

        self.tail = group;
        self.count += 1;
    }

    fn wake(self) -> usize {
        let mut group = self.head;
        while !group.is_null() {
            // SAFETY: the claimant owns wake responsibility for this pinned
            // group. Read everything needed before waking because the target
            // may immediately run, unlink its registrations, and return.
            let (next, target) = unsafe {
                let group_ref = &*group;
                (
                    group_ref.wake_next.load(Ordering::Relaxed),
                    group_ref.target(),
                )
            };
            target.wake();
            group = next;
        }
        self.count
    }
}

/// Check before constructing a wait set, which may allocate for large sets.
pub(crate) fn assert_wait_context() {
    assert!(
        arch::irqstate() && !smp::in_interrupt_context(),
        "parking: wait requires thread context with interrupts enabled"
    );
    context::assert_sleepable("parking: wait");
}

/// Wait for one source. `release` runs exactly once after registration and
/// outside all buckets, including on the ready fast path. It may unlock the
/// predicate mutex. It must leave the current thread runnable.
pub(crate) fn wait(entries: &[Entry<'_>], release: impl FnOnce()) -> usize {
    assert!(!entries.is_empty(), "parking: empty wait set");
    assert_wait_context();
    if let Some(index) = entries
        .iter()
        .position(|entry| !entry.source.should_wait(entry.ticket))
    {
        release();
        return index;
    }

    let current = sched::current_thread();
    // SAFETY: the scheduler keeps its current thread live while it executes.
    let seq = unsafe { (&*current).prepare_park() };
    let group = core::pin::pin!(WaitGroup::new(current, seq));
    let group = group.as_ref().get_ref();
    let pointer = (group as *const WaitGroup).cast();
    let make_node = |index: usize| Node::new(entries[index].source.key(), pointer, index);
    if entries.len() == 1 {
        let node = core::pin::pin!(make_node(0));
        wait_registered(
            entries,
            core::slice::from_ref(node.as_ref().get_ref()),
            group,
            release,
        )
    } else if entries.len() <= INLINE_WAITERS {
        let nodes = core::pin::pin!(core::array::from_fn::<_, INLINE_WAITERS, _>(|index| {
            make_node(index.min(entries.len() - 1))
        }));
        wait_registered(
            entries,
            &nodes.as_ref().get_ref()[..entries.len()],
            group,
            release,
        )
    } else {
        // A boxed slice keeps its nodes stable even if the Box itself moves.
        let nodes = (0..entries.len())
            .map(make_node)
            .collect::<Vec<_>>()
            .into_boxed_slice();
        wait_registered(entries, &nodes, group, release)
    }
}

/// Registers each source, parks, then unlinks any remaining registrations.
fn wait_registered(
    entries: &[Entry<'_>],
    nodes: &[Node],
    group: &WaitGroup,
    release: impl FnOnce(),
) -> usize {
    for (entry, node) in entries.iter().zip(nodes) {
        if group.winner().is_some() {
            break;
        }
        let ready = {
            let mut queue = queue(entry.source.key());
            if !entry.source.should_wait(entry.ticket) {
                true
            } else {
                // SAFETY: nodes and group stay pinned through cleanup below.
                // The entries borrow each source for the entire wait.
                unsafe {
                    queue.push(node);
                }
                entry.source.set_queued(true);
                // Notification may have skipped this bucket before QUEUED was
                // published. The RMW above acquires that notification, so this
                // second validation must see its changed state.
                if entry.source.should_wait(entry.ticket) {
                    false
                } else {
                    queue.remove(node);
                    entry.source.set_queued(!queue.is_empty());
                    true
                }
            }
        };
        if ready {
            if group.try_claim(node.token) {
                group.target().wake();
            }
            break;
        }
    }

    // Mutex unlock can wake its own parking bucket. Never call it under an
    // event bucket, even when the two keys hash to different buckets.
    release();
    // Always consume the matching wake, even if a winner is already visible:
    // its claimant may still be using the group to construct a wake batch.
    arch::irqset(false);
    sched::park_current(group.thread, group.park_seq);

    for (entry, node) in entries.iter().zip(nodes) {
        let mut queue = queue(entry.source.key());
        queue.remove(node);
        entry.source.set_queued(!queue.is_empty());
    }
    group.winner().expect("parking: resumed without a winner")
}

/// Claims the oldest eligible registration for this source.
pub(crate) fn wake_one(source: &impl WaitSource) -> bool {
    wake_waiters(source, 1) != 0
}

/// Claims all eligible registrations before delivering their scheduler wakes.
pub(crate) fn wake_all(source: &impl WaitSource) -> usize {
    wake_waiters(source, usize::MAX)
}

/// Claims waiters under the bucket and wakes them after unlocking.
fn wake_waiters(source: &impl WaitSource, limit: usize) -> usize {
    let batch = {
        let mut batch = WakeBatch::new();
        let mut queue = queue(source.key());
        while let Some(node) = queue.pop() {
            let pointer = node.data.cast::<WaitGroup>().cast_mut();
            // SAFETY: the bucket protects the pinned payload. A successful
            // claim keeps it alive until this batch delivers its wake.
            if unsafe { &*pointer }.try_claim(node.token) {
                batch.push(pointer);
                if batch.count == limit {
                    break;
                }
            }
        }
        source.set_queued(!queue.is_empty());
        batch
    };
    batch.wake()
}
