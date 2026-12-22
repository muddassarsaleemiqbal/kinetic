//! Bench 4 (`terrain.md` §9.2): four lanes side by side on T1's ground: C2's 40 t dozer on its own engine, oil and tracks
//! pushing T3's 50 m³ heap 40 m and back, its operator's levers or a person's working it; and on a strip of field pressed by earlier
//! traffic, T4's tractor ploughing and T4's dozer ripping, each the rig its own scene built (§143, §152), on ideal drives; and beside them a
//! power harrow with its packer over 60 m of the same field ([`Harrow`]).

use kn_physics::{Settings, World};
use kn_terrain::{Terrain, Weather};

use super::super::harrow::{Harrow, Works};
use super::super::{Machine, Site, dozer::heap, tillage, trench};
use crate::traction::dozer::{self, Cabs};

/// The dozer's lane along z, m, and the field's first strip's edge.
const LANE: f64 = 0.0;
const FIELD: f64 = 24.0;
/// How far past the strips the harrow's lane lies, m.
const HARROWED: f64 = 3.0;

/// Bench 4, and its dozer's cab.
pub(super) fn bench() -> (Site, Cabs) {
    let mut world = World::new(Settings::default());
    let map = trench::ground();
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    let dozer = dozer::dozer(&mut world, &map, (1, true), LANE);
    let mut cabs = Cabs::default();
    if let Some((d, gauge, hull)) = dozer {
        cabs = Cabs::of([(gauge, hull)]);
        machines.push(Box::new(d));
    }
    let strip = tillage::STRIP;
    for (j, kind) in (0u32..).zip([tillage::tractor(), tillage::dozer()]) {
        let middle = FIELD + strip * (f64::from(j) + 0.5);
        if let Some(r) = tillage::strip(&mut world, 2 + j, &kind, middle, strip) {
            machines.push(Box::new(r));
        }
    }
    if let Some(h) = Harrow::new(&mut world, 4, Works::default(), (FIELD + 2.0 * strip + HARROWED, 15.0, 75.0)) {
        machines.push(Box::new(h));
    }
    let mut terrain = Terrain::new(map);
    let placed = heap(&mut terrain, &[LANE]);
    tillage::press_fields(&mut terrain, &[(FIELD, 2.0 * strip + 2.0 * HARROWED)]);
    (Site::new(world, terrain, Weather::default(), machines).with_placed(placed), cabs)
}
