//! The binary form of a full-state save (`PLAN.md` §17.6 point 9, `docs/decisions.md` §124): any `serde` value
//! written as plain data, every number as its exact bits in little-endian order, in the order the value's fields are
//! declared, so a save read back gives the same value bit for bit and a run restored from it goes on exactly as the
//! run it was taken from.
//!
//! The form is the simplest that is exact, and it describes nothing but the data: fixed-width integers and floats,
//! a `u8` for a bool or an option's tag, a `u32` for an enum's variant, a `u64` length before a string, a byte array,
//! a sequence or a map, and nothing for a unit or a struct's frame. A save opens with [`MAGIC`] and the form's
//! [`VERSION`]; reading checks both and that the whole save was read.

pub mod array;
mod error;
mod read;
mod write;

pub use error::Error;
pub use read::from_bytes;
pub use write::to_bytes;

/// The first bytes of every save.
pub const MAGIC: [u8; 4] = *b"KNSV";
/// The form's version: a change to the form, or to a saved type's fields, changes it.
pub const VERSION: u32 = 1;

#[cfg(test)]
mod tests;
