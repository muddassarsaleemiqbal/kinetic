//! The terrain scenes' save gate (plan 1.10, `terrain.md` §8 test 13): a site saved part way through and read back
//! is bit for bit the one it was saved from, and goes on bit for bit as it would have.
//!
//! As the stress scenes' gate does (plan 1.06, `crate::save`), two copies of a scene are built and stepped alike;
//! the second is then read back from the first's save ([`Site::save`], [`Site::load`]): its multibody world and its
//! terrain made afresh from the bytes. A save that lost anything the next steps read (a held impulse, a parcel in
//! flight, a cell's kept pressure, a region put away, the weather it missed) shows as the two copies' hashes parting.

use super::{Site, TerrainKind};

/// What the save gate found for one scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SiteTrip {
    /// The save's size, bytes.
    pub bytes: usize,
    /// The scene's hash when it was saved.
    pub saved: u64,
    /// The hashes of the scene stepped on and of its restored copy stepped on alike.
    pub after: [u64; 2],
}

/// Steps `site` `frames` frames.
fn run(site: &mut Site, frames: u32) {
    for _ in 0..frames {
        let _ = site.frame();
    }
}

/// Builds `kind` at scale `k` twice, steps both `before` frames, reads the second back from the first's save, checks
/// that the restored copy saves the same bytes and hashes the same, and steps both `after` more.
///
/// # Errors
///
/// A save that cannot be written or read, a restored copy that saves or hashes differently, or a scene whose two
/// copies differ before the save.
pub fn round_trip(kind: TerrainKind, k: u32, before: u32, after: u32) -> Result<SiteTrip, String> {
    let name = kind.name();
    let mut a = kind.build(k);
    let mut b = kind.build(k);
    run(&mut a, before);
    run(&mut b, before);
    let saved = a.hash();
    if b.hash() != saved {
        return Err(format!("{name}: its two copies differ before the save"));
    }
    let bytes = a.save().map_err(|e| format!("{name}: {e}"))?;
    b.load(&bytes).map_err(|e| format!("{name}: {e}"))?;
    if b.save().map_err(|e| format!("{name}: {e}"))? != bytes {
        return Err(format!("{name}: the restored copy saves differently"));
    }
    if b.hash() != saved {
        return Err(format!("{name}: the restored copy's hash differs from the saved site's"));
    }
    run(&mut a, after);
    run(&mut b, after);
    Ok(SiteTrip { bytes: bytes.len(), saved, after: [a.hash(), b.hash()] })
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
