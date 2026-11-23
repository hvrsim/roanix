//! Typed device properties.
//!
//! Properties model firmware and bus metadata such as device-tree cells, ACPI
//! identifiers, and PCI configuration attributes. They are populated while a
//! device is being built and frozen when it is published, so lookups on a live
//! device need no locking.

use alloc::{boxed::Box, string::String, vec::Vec};

use super::error::{Error, Result};

/// Value stored under a property name.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PropValue {
    /// A single unsigned 32-bit cell.
    U32(
        /// Unsigned 32-bit value.
        u32,
    ),
    /// A single unsigned 64-bit cell.
    U64(
        /// Unsigned 64-bit value.
        u64,
    ),
    /// A UTF-8 string.
    Str(
        /// Owned UTF-8 text.
        Box<str>,
    ),
    /// An ordered list of UTF-8 strings, such as `compatible`.
    StrList(
        /// Owned strings in firmware order.
        Box<[Box<str>]>,
    ),
    /// An ordered list of 32-bit cells.
    U32List(
        /// Cells in their decoded order.
        Box<[u32]>,
    ),
    /// An ordered list of 64-bit cells.
    U64List(
        /// Cells in their decoded order.
        Box<[u64]>,
    ),
    /// Opaque bytes preserved verbatim.
    Bytes(
        /// Original bytes from the provider.
        Box<[u8]>,
    ),
}

impl PropValue {
    /// Returns the number of elements or bytes in the property.
    pub fn len(&self) -> usize {
        match self {
            Self::U32(_) | Self::U64(_) | Self::Str(_) => 1,
            Self::StrList(values) => values.len(),
            Self::U32List(values) => values.len(),
            Self::U64List(values) => values.len(),
            Self::Bytes(values) => values.len(),
        }
    }

    /// Returns the scalar or first list cell as an unsigned integer.
    pub fn as_u64(&self) -> Option<u64> {
        match self {
            Self::U32(value) => Some(u64::from(*value)),
            Self::U64(value) => Some(*value),
            Self::U32List(values) => values.first().map(|value| u64::from(*value)),
            Self::U64List(values) => values.first().copied(),
            _ => None,
        }
    }

    /// Returns the string at `index` for string-valued properties.
    pub fn string_at(&self, index: usize) -> Option<&str> {
        match self {
            Self::Str(value) if index == 0 => Some(value),
            Self::StrList(values) => values.get(index).map(|value| &**value),
            _ => None,
        }
    }

    /// Returns whether any string in this property equals `text`.
    pub fn contains_string(&self, text: &str) -> bool {
        match self {
            Self::Str(value) => &**value == text,
            Self::StrList(values) => values.iter().any(|value| &**value == text),
            _ => false,
        }
    }

    /// Returns the cell at `index` for integer-list properties.
    pub fn cell_at(&self, index: usize) -> Option<u64> {
        match self {
            Self::U32(value) if index == 0 => Some(u64::from(*value)),
            Self::U64(value) if index == 0 => Some(*value),
            Self::U32List(values) => values.get(index).map(|value| u64::from(*value)),
            Self::U64List(values) => values.get(index).copied(),
            _ => None,
        }
    }

    /// Returns raw bytes for opaque properties.
    pub fn bytes(&self) -> Option<&[u8]> {
        match self {
            Self::Bytes(value) => Some(value),
            _ => None,
        }
    }
}

/// Mutable property collection used while a device is being built.
#[derive(Default)]
pub struct PropertyBuilder {
    /// Entries collected in insertion order until the builder is frozen.
    entries: Vec<(Box<str>, PropValue)>,
}

impl PropertyBuilder {
    /// Creates an empty builder.
    pub const fn new() -> Self {
        Self {
            entries: Vec::new(),
        }
    }

    /// Inserts or replaces `name`.
    pub fn set(&mut self, name: &str, value: PropValue) -> Result<()> {
        if name.is_empty() || name.len() > MAX_NAME {
            return Err(Error::InvalidArgument);
        }
        match self.entries.iter_mut().find(|(key, _)| &**key == name) {
            Some(entry) => entry.1 = value,
            None => {
                if self.entries.len() >= MAX_PROPERTIES {
                    return Err(Error::NoSpace);
                }
                self.entries
                    .push((String::from(name).into_boxed_str(), value));
            }
        }
        Ok(())
    }

    /// Freezes the collection into its published form.
    pub fn build(mut self) -> Properties {
        self.entries
            .sort_unstable_by(|left, right| left.0.cmp(&right.0));
        Properties {
            entries: self.entries.into_boxed_slice(),
        }
    }
}

/// Maximum number of properties on one device.
pub const MAX_PROPERTIES: usize = 256;
/// Maximum property-name length in bytes.
pub const MAX_NAME: usize = 128;

/// Immutable property collection attached to a published device.
#[derive(Default)]
pub struct Properties {
    /// Immutable entries sorted by name for binary search.
    entries: Box<[(Box<str>, PropValue)]>,
}

impl Properties {
    /// Creates an empty collection.
    pub fn empty() -> Self {
        Self::default()
    }

    /// Looks up a property by name.
    pub fn get(&self, name: &str) -> Option<&PropValue> {
        self.entries
            .binary_search_by(|(key, _)| (**key).cmp(name))
            .ok()
            .map(|index| &self.entries[index].1)
    }

    /// Returns whether the property `name` lists `text`.
    pub fn has_string(&self, name: &str, text: &str) -> bool {
        self.get(name)
            .is_some_and(|value| value.contains_string(text))
    }
}
