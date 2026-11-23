//! The C application binary interface.
//!
//! The [`loader`] prepares executable module images and resolves imports from
//! the closed [`api`] export list. The ABI adapters translate foreign records
//! and statuses at entry and retain framework resources through typed receipts.
//! Teardown revokes those receipts after calls, workers, and callbacks drain.

pub mod api;
pub mod events;
pub mod loader;
pub mod mutexes;
mod node;
pub mod types;
