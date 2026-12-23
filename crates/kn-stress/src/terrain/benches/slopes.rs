//! Bench 5 (`terrain.md` §9.2): bearing and faces. A crane's narrow outrigger pad and a wide cribbing mat carry the
//! same 150 kN on soft clay side by side: the pad's pressure passes the clay's bearing capacity and it punches in, the
//! mat's stays far under it and it settles a little (Terzaghi 1943; Vesić 1973; `terrain.md` §8 tests 11 and 20).
//! Beyond them two pits 2 m deep are cut with sheer sides, one in dry sand and one in clay: the sand's faces cave to
//! its angle of repose, the clay's cohesion holds its faces up (Culmann's wedge, `kn_terrain_world::stable_height`).
//!
//! Beside the sand's pit a trench box holds the faces of a trench up until a crane draws it out ([`super::shored`]).
//!
//! The design's clay bank that caves once rain soaks it waits for the soaked-in water to raise the ground's
//! saturation, which needs cited porosities and wetting depths (#109); the faces here differ by soil, not by rain.

use kn_physics::{Settings, World};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, Strata};
use kn_units::Seconds;

use super::super::{Machine, Site};
use super::ground::{Band, banded};
use super::pick::Wetness;
use super::press::{Control, Spec, press};
use super::shored::{TRENCH, TrenchBox};

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// The load on each, N, reached over this many seconds.
const LOAD: f64 = 150_000.0;
const RAMP: f64 = 6.0;
/// The outrigger's pad and the mat, square, m, and their places (x, z).
const PAD: f64 = 0.5;
const MAT: f64 = 2.4;
const PAD_AT: [f64; 2] = [6.0, 4.0];
const MAT_AT: [f64; 2] = [6.0, 12.0];
/// The pits: their corner cells (x, z) and how many they are across and along, and their depth, in units; the cut soil is laid this many
/// cells past each along x.
const PITS: [[(i64, i64); 2]; 3] = [[(16, 192), (32, 32)], [(16, 320), (32, 32)], TRENCH];
const DEPTH: i64 = 2 * PER_METER;
const AWAY: i64 = 48;
/// The bands: soft clay under the pads, dry sand and clay under the pits, along z, m.
const SAND: [f64; 2] = [20.0, 32.0];
/// Dry sand's moisture byte, saturation 0.1.
const DRY: u8 = 26;

/// Bench 5, its clay as wet as `wet`.
pub(super) fn bench(wet: Wetness) -> Site {
    let m = |x: i64| x * PER_METER;
    let clay = || Strata::new(&[(SoilKind::Clay, m(4))]);
    let sand = Band { z: SAND, strata: Strata::new(&[(SoilKind::Sand, m(4))]), moisture: DRY };
    let map = banded(clay(), wet.byte(), vec![sand]);
    let saturation = f64::from(wet.byte()) / 255.0;
    let mut world = World::new(Settings::default());
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    for (i, (label, size, at)) in (0u32..).zip([("outrigger pad", PAD, PAD_AT), ("cribbing mat", MAT, MAT_AT)]) {
        let spec = Spec {
            label: label.to_owned(),
            kind: SoilKind::Clay,
            saturation,
            at,
            size: [size, size],
            control: Control::Load(vec![(0.0, 0.0), (RAMP, LOAD)]),
        };
        if let Some(p) = press(&mut world, 500 + i, spec) {
            machines.push(Box::new(p));
        }
    }
    let mut terrain = Terrain::new(map);
    let held = TrenchBox::new(&mut world);
    if let Some(held) = held {
        terrain.set_shores(held.shores(&world));
        machines.push(Box::new(held));
    }
    pits(&mut terrain);
    Site::new(world, terrain, Weather::default(), machines)
}

/// Cuts the pits and lays their soil beside them, before the bench starts.
fn pits(terrain: &mut Terrain) {
    let dt = Seconds::new(1.0 / 240.0);
    let mut cuts = Vec::new();
    for (body, &[(x0, z0), (across, along)]) in (0u32..).zip(&PITS) {
        for z in z0..z0 + along {
            for x in x0..x0 + across {
                let sub = u32::try_from(cuts.len()).unwrap_or(u32::MAX);
                cuts.push(Commit { body, sub, edit: Edit::Cut { cell: CellPos::new(x, z), units: DEPTH } });
            }
        }
    }
    let _ = terrain.step(cuts, &Weather::default(), dt);
    let mut drops = Vec::new();
    for (body, mut soil) in terrain.take_cut() {
        let Some(&[(x0, z0), (across, along)]) = PITS.get(usize::try_from(body).unwrap_or(usize::MAX)) else {
            continue;
        };
        let cells: Vec<CellPos> =
            (z0..z0 + along).flat_map(|z| (x0 + AWAY..x0 + AWAY + across).map(move |x| CellPos::new(x, z))).collect();
        let mut left = u64::try_from(cells.len()).unwrap_or(1);
        for c in cells {
            let part = soil.take(soil.total() / left.max(1));
            left = left.saturating_sub(1);
            for kind in SoilKind::ALL {
                let ticks = u32::try_from(part.ticks(kind)).unwrap_or(u32::MAX);
                if ticks > 0 {
                    let sub = u32::try_from(drops.len()).unwrap_or(u32::MAX);
                    drops.push(Commit { body, sub, edit: Edit::Deposit { cell: c, kind, ticks } });
                }
            }
        }
    }
    let _ = terrain.step(drops, &Weather::default(), dt);
}
