//! The terrain scenes' save gate (plan 1.10, `terrain.md` §8 test 13): a site saved part way through and read back
//! is bit for bit the one it was saved from, and goes on bit for bit as it would have.
//!
//! The copy the save is read into is fresh from the builder, never stepped ([`crate::save::go_on`]): its multibody
//! world, its terrain and each machine's state come from the bytes. A save that lost anything the next steps read (a
//! held impulse, a parcel in flight, a cell's kept pressure, a machine's place in its cycle, a region put away, the
//! weather it missed) shows as the two copies parting.

use super::{Site, TerrainKind};
use crate::save::{RoundTrip, Whole, go_on};

impl Whole for Site {
    fn frame(&mut self) {
        let _ = Self::frame(self);
    }

    fn hash(&self) -> u64 {
        Self::hash(self)
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        Self::save(self)
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        Self::load(self, bytes)
    }
}

/// [`crate::save::go_on`] for `kind` at scale `k`: saved after `before` frames and run `after` more.
///
/// # Errors
///
/// A save that cannot be written or read, or a restored copy that saves or hashes otherwise than its original.
pub fn round_trip(kind: TerrainKind, k: u32, before: u32, after: u32) -> Result<RoundTrip, String> {
    go_on(kind.build(k), kind.build(k), before, after).map_err(|e| format!("{}: {e}", kind.name()))
}

#[cfg(test)]
mod tests {
    use super::round_trip;
    use crate::terrain::TerrainKind;

    /// T1 (an excavator digging, its soil in the bucket, in flight and on the spoil heap) saved part way through goes
    /// on bit for bit as the site it was saved from. Every scene is checked by `cargo run --example terrain_save`.
    #[test]
    fn a_trench_site_round_trips_bit_for_bit() {
        let r = round_trip(TerrainKind::Trench, 1, 6, 6).unwrap();
        assert_eq!(r.after[0], r.after[1], "{r:?}");
        assert!(r.bytes > 0);
    }
}
