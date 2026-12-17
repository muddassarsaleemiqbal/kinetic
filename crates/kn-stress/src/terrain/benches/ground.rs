//! A bench's ground: bands across z, each its own strata and moisture, in the macro tile at the origin.

use kn_terrain_world::{MacroCell, MacroMap, MacroTile, Strata};

/// Macro nodes are 2 m apart, 128 to a tile.
const NODE: f64 = 2.0;
const NODES: i64 = 128;

/// One band: from `z0` to `z1` along z, m, its strata and its moisture byte.
pub(super) struct Band {
    pub(super) z: [f64; 2],
    pub(super) strata: Strata,
    pub(super) moisture: u8,
}

/// Flat ground at 0 of `base` strata, as wet as `moisture`, with `bands` laid across it in the first 256 m square.
pub(super) fn banded(base: Strata, moisture: u8, bands: Vec<Band>) -> MacroMap {
    let mut map = MacroMap::flat(0, base.clone());
    let under = map.add_strata(base);
    let mut tile = MacroTile::filled(MacroCell { strata: under, base_moisture: moisture, ..MacroCell::default() });
    for band in bands {
        let strata = map.add_strata(band.strata);
        for j in 0..NODES {
            let z = NODE * f64_of(j);
            if !(band.z[0]..band.z[1]).contains(&z) {
                continue;
            }
            for i in 0..NODES {
                if let Some(c) = tile.cell_mut(i, j) {
                    c.strata = strata;
                    c.base_moisture = band.moisture;
                }
            }
        }
    }
    map.set_tile(0, 0, tile);
    map
}

/// `n` as an `f64` (exact for the counts here).
pub(super) fn f64_of(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from)
}
