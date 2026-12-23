//! Bench 4 (`terrain.md` §9.2): four lanes side by side on T1's ground: C2's 40 t dozer on its own engine, oil and tracks
//! pushing T3's 50 m³ heap 40 m and back, its operator's levers or a person's working it; and on a strip of field pressed by earlier
//! traffic, T4's tractor ploughing and T4's dozer ripping, each the rig its own scene built (§143, §152), on ideal drives; and beside them a
//! power harrow with its packer over 60 m of the same field ([`Harrow`]). The harrow's scrapers are off, and 20 m of its lane are clay wet enough to
//! stick: there its roller clogs.

use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{MacroCell, MacroMap, MacroTile, Strata};

use super::super::harrow::{Harrow, Works};
use super::super::{Machine, Site, dozer::heap, tillage, trench};
use crate::traction::dozer::{self, Cabs};

/// The dozer's lane along z, m, and the field's first strip's edge.
const LANE: f64 = 0.0;
const FIELD: f64 = 24.0;
/// Where the dozer's laser stands on its tripod, m.
const LASER: DVec3 = DVec3::new(20.0, 0.0, -14.0);
/// How far past the strips the harrow's lane lies, m.
const HARROWED: f64 = 3.0;

/// Where the clay lies across the harrow's lane, in the map's cells of 2 m along x and z, how deep, in 40 µm, and how wet it is, of 255.
const CLAY: [core::ops::Range<i64>; 2] = [15..25, 28..33];
const DEEP: i64 = 3 * 25_000;
const WET: u8 = 191;

/// `map` with the clay.
fn with_clay(mut map: MacroMap) -> MacroMap {
    let clay = map.add_strata(Strata::new(&[(SoilKind::Clay, DEEP)]));
    let own = map.node(0, 0);
    let mut tile = MacroTile::filled(own);
    let [along, across] = CLAY;
    for (i, j) in along.flat_map(|i| across.clone().map(move |j| (i, j))) {
        if let Some(cell) = tile.cell_mut(i, j) {
            *cell = MacroCell { strata: clay, base_moisture: WET, ..own };
        }
    }
    map.set_tile(0, 0, tile);
    map
}

/// Bench 4, and its dozer's cab.
pub(super) fn bench() -> (Site, Cabs) {
    let mut world = World::new(Settings::default());
    let strip = tillage::STRIP;
    let lane = FIELD + 2.0 * strip + HARROWED;
    let map = with_clay(trench::ground());
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    let dozer = dozer::dozer(&mut world, &map, (1, true), LANE);
    let mut cabs = Cabs::default();
    if let Some((d, gauge, hull)) = dozer {
        cabs = Cabs::of([(gauge, hull)]);
        machines.push(Box::new(d.with_laser(&mut world, LASER)));
    }
    for (j, kind) in (0u32..).zip([tillage::tractor(), tillage::dozer()]) {
        let middle = FIELD + strip * (f64::from(j) + 0.5);
        if let Some(r) = tillage::strip(&mut world, 2 + j, &kind, middle, strip) {
            machines.push(Box::new(r));
        }
    }
    if let Some(h) = Harrow::new(&mut world, 4, Works { scraped: false, ..Works::default() }, (lane, 15.0, 75.0)) {
        machines.push(Box::new(h));
    }
    let mut terrain = Terrain::new(map);
    let placed = heap(&mut terrain, &[LANE]);
    tillage::press_fields(&mut terrain, &[(FIELD, 2.0 * strip + 2.0 * HARROWED)]);
    (Site::new(world, terrain, Weather::default(), machines).with_placed(placed), cabs)
}
