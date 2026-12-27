//! The site's ground and the machines that work it: loam and clay dug by the excavators, pushed by the dozers and
//! levelled by the loaders, and the rock floor the haulers' road runs on.

use kn_math::DVec3;
use kn_physics::{BodyId, World};
use kn_terrain::Terrain;
use kn_terrain_soil::Ledger;
use kn_terrain_world::{MacroCell, MacroMap, MacroTile, Strata};

use super::YardSize;
use crate::machines::field::Kind;
use crate::shared::field_machine;
use crate::terrain::far::Parts;
use crate::terrain::mud::Lane;
use crate::terrain::{Machine, dozer::heap, trench};
use crate::traction::dozer::machine::dozer;
use crate::traction::excavator::machine::excavator;
use crate::traction::hauler::{Hauler, SPEED};

/// A site's length along z, m: at a larger scale the sites lie side by side.
pub(super) const SITE: f64 = 500.0;
/// Each kind's lines along x, m along z from its site's edge: the first, how far apart, and how many to a site.
const TRENCHES: (f64, f64, u32) = (15.0, 12.0, 10);
const HEAPS: (f64, f64, u32) = (150.0, 24.0, 5);
/// The loaders level past the dozers' lanes' ends, m along x.
const LEVELLING: f64 = 120.0;
/// The haul road's loop: its middle line, its straights' ends, its half circles' radius, and its haulers a site.
const ROAD: Lane = Lane { z: 320.0, ends: [40.0, 460.0], radius: 20.0 };
const HAULERS: u32 = 15;
/// Where along the road each stops to be loaded, m: 66 m behind one another, each has gone on before the next comes.
const LOADING: f64 = 210.0;
/// The rock floor about it, m along z either side of its middle.
const FLOOR: f64 = 28.0;
/// The numbers the machines' tools, tracks, tyres and collision groups go by, each kind's its own (a crawler's tracks
/// take ten times its number, a hauler's tyres a hundred times).
const EXCAVATOR: u32 = 300;
const DOZER: u32 = 1_000;
const HAULER: u32 = 2_000;
const LOADER: u32 = 100_001;

/// The ground with its machines on it.
pub(super) struct Ground {
    pub(super) terrain: Terrain,
    /// The loose soil laid as the dozers' heaps.
    pub(super) placed: Ledger,
    pub(super) machines: Vec<Box<dyn Machine>>,
    /// Their main bodies, in their order, and all of each one's, that first.
    pub(super) bodies: Vec<BodyId>,
    pub(super) parts: Parts,
}

/// Where number `k` of a kind on `lines` works, m along z.
fn line((first, apart, per): (f64, f64, u32), k: u32) -> f64 {
    SITE * f64::from(k / per) + first + apart * f64::from(k % per)
}

/// The ground of `sites` sites: T1's loam over clay over sand, and rock under the haul roads.
fn map(sites: u32) -> MacroMap {
    let mut map = trench::ground();
    let rock = map.add_strata(Strata::new(&[]));
    // Macro nodes are 2 m apart, 128 to a tile.
    let rows = 250 * i64::from(sites);
    for tz in 0..=rows / 128 {
        for tx in 0i64..2 {
            let mut tile = MacroTile::filled(MacroCell::default());
            for j in 0i64..128 {
                let z = 2.0 * f64::from(i32::try_from(tz * 128 + j).unwrap_or(0));
                if ((z % SITE) - ROAD.z).abs() > FLOOR || tz * 128 + j >= rows {
                    continue;
                }
                for i in 0i64..128 {
                    if let Some(c) = tile.cell_mut(i, j) {
                        c.strata = rock;
                    }
                }
            }
            map.set_tile(tx, tz, tile);
        }
    }
    map
}

impl Ground {
    /// The ground's machines of `size` in `world`. `None` where one cannot be built.
    pub(super) fn new(world: &mut World, size: YardSize) -> Option<Self> {
        let map = map(size.haulers.div_ceil(HAULERS).max(1));
        let (mut machines, mut bodies): (Vec<Box<dyn Machine>>, Vec<BodyId>) = (Vec::new(), Vec::new());
        let mut parts = Parts::new(world);
        let mut stands = |world: &World, main: BodyId| {
            bodies.push(main);
            parts.built(world, main);
        };
        let trenches: Vec<f64> = (0..size.excavators).map(|k| line(TRENCHES, k)).collect();
        for (id, &z) in (EXCAVATOR..).zip(&trenches) {
            let (machine, _, hull) = excavator(world, &map, (id, z))?;
            machines.push(machine);
            stands(world, hull);
        }
        let heaps: Vec<f64> = (0..size.dozers).map(|k| line(HEAPS, k)).collect();
        for (id, &z) in (DOZER..).zip(&heaps) {
            let (machine, _, hull) = dozer(world, &map, (id, false), z)?;
            machines.push(Box::new(machine));
            stands(world, hull);
        }
        for k in 0..size.loaders {
            let at = DVec3::new(LEVELLING, 0.0, line(HEAPS, k));
            let (machine, chassis) = field_machine(world, at, Kind::loader(), LOADER + 4 * k)?;
            machines.push(machine);
            stands(world, chassis);
        }
        for k in 0..size.haulers {
            let road = Lane { z: ROAD.z + SITE * f64::from(k / HAULERS), ..ROAD };
            let s = road.length() * f64::from(k % HAULERS) / f64::from(HAULERS);
            let hauler = Hauler::new(world, HAULER + k, (road, s), SPEED)?.stopping_at(LOADING);
            stands(world, hauler.front());
            machines.push(Box::new(hauler));
        }
        let mut terrain = Terrain::new(map);
        trench::pit(&mut terrain, &trenches);
        let placed = heap(&mut terrain, &heaps);
        Some(Self { terrain, placed, machines, bodies, parts })
    }
}
