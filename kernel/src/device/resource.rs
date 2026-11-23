//! Descriptive hardware resources attached to a device.
//!
//! Resources describe what a device physically occupies: register windows, I/O
//! port ranges, bus-address windows, and interrupt lines. They deliberately
//! carry no capability or dependency semantics. Software relationships between
//! drivers are expressed with interfaces instead. Keeping the two concerns
//! apart is what lets a driver consume a service that is not an ancestor in the
//! device tree.

use alloc::{boxed::Box, string::String};

use super::error::{Error, Result};

/// Resource category.
pub mod kind {
    /// Memory-mapped register or buffer window, described by physical address.
    pub const MEM: u32 = 1;
    /// Numbering window delegated to a child bus, such as PCI bus numbers.
    pub const BUS: u32 = 5;
}

/// Maximum number of resources on one device.
pub const MAX_RESOURCES: usize = 64;

/// One physical range or line occupied by a device.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Resource {
    /// Resource category, one of the [`kind`] constants.
    pub kind: u32,
    /// Resource attributes supplied by the enumerator.
    pub flags: u32,
    /// First address, port, or interrupt number in the range.
    pub start: u64,
    /// Number of bytes, ports, or lines covered.
    pub size: u64,
    /// Optional bus-visible alias of `start` used for DMA translation.
    pub bus_start: u64,
    /// Optional human-readable label such as a device-tree `reg-names` entry.
    pub name: Option<Box<str>>,
}

impl Resource {
    /// Creates a resource covering `size` units starting at `start`.
    pub fn new(kind: u32, flags: u32, start: u64, size: u64) -> Result<Self> {
        if !(kind::MEM..=kind::BUS).contains(&kind) {
            return Err(Error::InvalidArgument);
        }
        if size == 0 || start.checked_add(size - 1).is_none() {
            return Err(Error::InvalidArgument);
        }
        Ok(Self {
            kind,
            flags,
            start,
            size,
            bus_start: start,
            name: None,
        })
    }

    /// Attaches a label to this resource.
    pub fn with_name(mut self, name: &str) -> Self {
        if !name.is_empty() {
            self.name = Some(String::from(name).into_boxed_str());
        }
        self
    }
}

/// Returns the `index`-th resource of `kind` within `resources`.
pub fn find(resources: &[Resource], kind: u32, index: usize) -> Option<&Resource> {
    resources
        .iter()
        .filter(|resource| resource.kind == kind)
        .nth(index)
}

/// Returns the resource of `kind` labelled `name`.
pub fn find_named<'a>(resources: &'a [Resource], kind: u32, name: &str) -> Option<&'a Resource> {
    resources.iter().find(|resource| {
        resource.kind == kind && resource.name.as_ref().is_some_and(|label| &**label == name)
    })
}
