//! The storm's water on the dig: what an hour of it left standing round the trench, running into the cut from the start.

use kn_terrain::Terrain;
use kn_terrain_world::{CellPos, PATCH_CELLS, PatchKey};
use kn_units::Meters;

/// Where the running water's site is, m east and south: over the excavator's trench, at its start.
pub(super) const DIG: (Meters, Meters) = (Meters::new(0.0), Meters::new(40.0));
/// The water standing round it, nm: 10 mm.
const STANDS: u32 = 10_000_000;
/// The patches under water on each side of the middle one: 20 m square, 15 % of the site's cells, against the design's
/// 10 % flowing.
const ROUND: i64 = 2;

/// Lays the water on the ground round the dig, down to the water line of the ground there: none stands in the trench yet.
pub(super) fn flood(terrain: &mut Terrain) {
    let (px, pz) = PatchKey::of(CellPos::under(DIG.0, DIG.1)).coords();
    let grass = terrain.world().surface(CellPos::under(DIG.0, Meters::new(DIG.1.value() - 6.0)));
    for (dx, dz) in (-ROUND..=ROUND).flat_map(|z| (-ROUND..=ROUND).map(move |x| (x, z))) {
        let key = PatchKey::at(px + dx, pz + dz);
        terrain.make(key);
        let o = key.origin();
        for (x, z) in (0..PATCH_CELLS).flat_map(|z| (0..PATCH_CELLS).map(move |x| (x, z))) {
            let cell = CellPos::new(o.x + x, o.z + z);
            if (terrain.world().surface(cell) - grass).abs() < 0.01 {
                let _ = terrain.set_water(cell, STANDS);
            }
        }
    }
}
