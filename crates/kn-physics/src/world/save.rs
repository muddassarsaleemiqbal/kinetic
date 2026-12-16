//! Full-state save and restore (plan 1.06): a world written to bytes and read back is the same world, bit for bit,
//! so it goes on exactly as the one it was saved from (`World::write_state` agrees step after step).
//!
//! Everything the world carries is written, structure and state alike, through `serde` in `kn-save`'s fixed binary
//! form. Two things are left out because they are rebuilt from what is written: each body's collider, made again
//! from its shape (`BodyEntry`), and the packed solver's one step of working state (`Lone`), made afresh at the next
//! step's start exactly as a clone's is.

use super::World;

impl World {
    /// The world as bytes, everything it carries from one step to the next.
    ///
    /// # Errors
    ///
    /// If a part of it cannot be written ([`kn_save::Error`]); a world's parts all have known sizes, so in practice
    /// none.
    pub fn save(&self) -> Result<Vec<u8>, kn_save::Error> {
        kn_save::to_bytes(self)
    }

    /// A world read back from [`World::save`]'s bytes.
    ///
    /// # Errors
    ///
    /// If `bytes` is not a whole save of this version ([`kn_save::Error`]).
    pub fn restore(bytes: &[u8]) -> Result<Self, kn_save::Error> {
        kn_save::from_bytes(bytes)
    }
}
