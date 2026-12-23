//! Bench 12 (`terrain.md` §3.7): two 12 t rollers side by side, each going back and forth over a lift of loam 0.3 m thick laid loose on
//! a bed that trucks have packed. One shakes its drum at 30 Hz, the other rolls by its weight alone, and packs less in as many passes.

use kn_physics::{Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{MacroMap, Strata};

use super::super::roller::{Roller, Rolling, lift};
use super::super::{Machine, Site, tillage};

/// The lanes' middles, how wide each lift is, and how far along it goes, m; how thick it is laid.
const LANES: [f64; 2] = [3.0, 9.0];
const WIDE: f64 = 5.0;
const LIFT: ([f64; 2], f64) = ([7.5, 25.0], 2.0);
const THICK: f64 = 0.3;
/// Where a drum turns about, m along: off the ramp, and on the lift.
const ENDS: [f64; 2] = [5.0, 20.0];
/// The loam's depth, 40 µm units, and its water, of 255: near the optimum.
const DEEP: i64 = 75_000;
const WET: u8 = 90;
/// What the bed has carried, Pa.
const BED: f64 = 400e3;

/// The bench.
pub(super) fn bench() -> Site {
    let mut world = World::new(Settings::default());
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, DEEP)])).with_moisture(WET));
    tillage::press_grounds(&mut terrain, &[([0.0, 26.0], [0.0, 12.0])], BED);
    let mut placed = Ledger::default();
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    for (id, (z, shakes)) in (1u32..).zip(LANES.into_iter().zip([Rolling::default().shakes, 0.0])) {
        placed.absorb(&mut lift(&mut terrain, LIFT, (z, WIDE), THICK));
        if let Some(r) = Roller::new(&mut world, id, Rolling { shakes, ..Rolling::default() }, (z, ENDS), 0.0) {
            machines.push(Box::new(r));
        }
    }
    Site::new(world, terrain, Weather::default(), machines).with_placed(placed)
}
