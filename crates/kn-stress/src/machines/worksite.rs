//! Scene T6 with real machines (`terrain.md` §7.1, plan 1.19): T6's construction site at the same places under the same
//! band of rain, every machine now worked by its own engine. `k` such sites side by side at scale `k`:
//! - four load-sensing hydraulic excavators (`digger`) digging T1's trenches, each loading its dump truck (`dumper`),
//!   whose engine drives it through a converter, a powershift box and two differentials to its tip and back;
//! - four dozers with hydrostatic transmissions (`hydrostat`) each pushing T3's heap 40 m and back;
//! - four tractors ploughing T4's strips through their drivelines (`powertrain`);
//! - twenty of C1's pickups on their own engines round T6's two loops in wet clay, without C1's stop, from which a
//!   pickup bogs.
//!
//! The ground differs from T6's where real tyres need it to, as a site is made ready:
//! - Each dump truck has a rolled gravel road along its lane (`hauler::road`).
//! - The pickups' loops are stripped of their topsoil: 0.5 m of the clay under it stands in its place, two thirds full
//!   of water where T6's mud is at 88 %. T6's test wheels were flotation tyres; a pickup's tyre sinks past its axle in
//!   that wet loam (`docs/decisions.md` §161), and in clay as wet as the loam it digs itself down to its sills (§721).
//!   The loops turn on paving at the ends of the field, with 10 m of loose gravel before it, as C1's do: wet clay does
//!   not hold a pickup round 8 m at 5 m/s, though T6's rigs were held to their heading.

use std::sync::{Arc, PoisonError};

use kn_physics::{Settings, World};
use kn_terrain::Terrain;
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{MacroCell, MacroMap, MacroTile, Strata};

use super::digger::{self, digger};
use super::dumper::Dumper;
use crate::terrain::everything::{DRIFT, FIELD, LANES, LOOPS, SITE, TRACTORS, TRENCHES, WET, WET_X, rain};
use crate::terrain::hauler::{Crew, ROLLED, TIP, crew_on, road};
use crate::terrain::mud::{ENDS, Lane, PER_LANE, RADIUS};
use crate::terrain::tillage::{STRIP, press_fields, press_grounds};
use crate::terrain::{Machine, Site, dozer::heap, trench};
use crate::traction::{dozer, mixed, plough};

#[cfg(test)]
mod tests;

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// Each site's machines are numbered from a multiple of this: their tyres are numbered from a hundred times their own
/// number, so no two sites share one.
const NUMBERS: u32 = 1_000_000;
/// The haul roads: from this far west of the trenches to this far past the farthest tip, and from this far to
/// this far off each trench, m: the macro ground's 2 m nodes under the truck's lane, which runs 4.5 m off it.
const ROAD: [f64; 2] = [-6.0, TIP + 8.0];
const VERGE: [f64; 2] = [-8.0, -2.0];

/// Where the loops' paving gives way to gravel and the gravel to mud, from either end of their field, m; and the gravel's
/// depth, C1's.
const PAVED: f64 = 20.0;
const LOOSE: f64 = 30.0;
const GRAVEL: i64 = 3 * PER_METER / 10;
/// The loops' clay: two thirds of its pores full, as wet as road pickups were tried through for half a minute without one
/// slowing below 4 m/s; at T6's 88 % every one of them bogs (`docs/decisions.md` §721).
const CLAY: u8 = 170;

/// What each of the site's machines shows after a step, by kind.
#[derive(Clone, Debug, Default)]
pub struct Reading {
    /// The excavators.
    pub diggers: Vec<digger::Reading>,
    /// The dozers.
    pub dozers: Vec<dozer::Reading>,
    /// The tractors.
    pub tractors: Vec<plough::Reading>,
    /// The pickups.
    pub pickups: Vec<mixed::Reading>,
}

/// T6 on real machines, and their gauges.
pub struct Scene {
    /// The site: the world, the terrain and its machines.
    pub site: Site,
    gauges: Gauges,
}

#[derive(Default)]
struct Gauges {
    diggers: Vec<digger::Gauge>,
    dozers: Vec<Arc<dozer::Gauge>>,
    tractors: Vec<Arc<plough::Gauge>>,
    pickups: Vec<Arc<mixed::Gauge>>,
}

impl Scene {
    /// `k` sites side by side along z; `None` where a machine cannot be built.
    #[must_use]
    pub fn new(k: u32) -> Option<Self> {
        let sites = k.max(1);
        let mut world = World::new(Settings::default());
        // Each machine on the solver that fits it (decision §1467).
        world.set_machine_solver(true);
        let map = ground(sites);
        let (mut machines, mut gauges) = (Vec::new(), Gauges::default());
        for site in 0..sites {
            let at = (&map, SITE * f64::from(site), NUMBERS * site);
            digging(&mut world, at, (&mut machines, &mut gauges))?;
            pushing(&mut world, at, (&mut machines, &mut gauges))?;
            driving(&mut world, at, (&mut machines, &mut gauges))?;
        }
        let along = |lines: &[f64]| -> Vec<f64> {
            (0..sites).flat_map(|s| lines.iter().map(move |z| SITE * f64::from(s) + z)).collect()
        };
        let (trenches, lanes) = (along(&TRENCHES), along(&LANES));
        let mut terrain = Terrain::new(map);
        trench::pit(&mut terrain, &trenches);
        let placed = heap(&mut terrain, &lanes);
        let fields: Vec<_> = along(&[FIELD]).iter().map(|z| (*z, STRIP * f64::from(TRACTORS))).collect();
        press_fields(&mut terrain, &fields);
        let roads: Vec<_> = trenches.iter().map(|z| (ROAD, VERGE.map(|v| z + v))).collect();
        press_grounds(&mut terrain, &roads, ROLLED);
        let site = Site::new(world, terrain, rain(), machines).with_placed(placed).drifting(DRIFT);
        Some(Self { site, gauges })
    }

    /// What each machine showed after the last step.
    #[must_use]
    pub fn reading(&self) -> Reading {
        let g = &self.gauges;
        Reading {
            diggers: g
                .diggers
                .iter()
                .map(|g| g.lock().unwrap_or_else(PoisonError::into_inner).reading.clone())
                .collect(),
            dozers: g.dozers.iter().map(|g| g.reading()).collect(),
            tractors: g.tractors.iter().map(|g| g.reading()).collect(),
            pickups: g.pickups.iter().map(|g| g.reading()).collect(),
        }
    }
}

/// [`Scene`]'s site at scale `k`; the bare ground if the world refused a machine.
#[must_use]
pub fn scene(k: u32) -> Site {
    Scene::new(k).map_or_else(
        || Site::new(World::new(Settings::default()), Terrain::new(ground(1)), rain(), Vec::new()),
        |s| s.site,
    )
}

/// Where a site is: the ground, its edge along z and its first machine's number.
type At<'a> = (&'a MacroMap, f64, u32);
/// Where its machines and their gauges go.
type Out<'a> = (&'a mut Vec<Box<dyn Machine>>, &'a mut Gauges);

/// The four excavators and their dump trucks.
fn digging(world: &mut World, (map, z0, base): At, (machines, gauges): Out) -> Option<()> {
    for (n, line) in (1u32..).zip(TRENCHES) {
        let (crew, gauge) = crew(world, map, (base + n, z0 + line))?;
        machines.push(Box::new(crew));
        gauges.diggers.push(gauge);
    }
    Some(())
}

/// The excavator numbered `id` on the trench along `line`, with its dump truck; and the excavator's instruments.
fn crew(world: &mut World, map: &MacroMap, (id, line): (u32, f64)) -> Option<(Crew, digger::Gauge)> {
    let (dig, gauge, _) = digger(world, map, (id, line))?;
    let truck = Dumper::new(world, dig.chute(), id + 30)?;
    Some((crew_on(dig, Box::new(truck), id + 30)?, gauge))
}

/// The four dozers.
fn pushing(world: &mut World, (map, z0, base): At, (machines, gauges): Out) -> Option<()> {
    for (n, line) in (5u32..).zip(LANES) {
        let (d, gauge, _) = dozer::dozer(world, map, (base + n, true), z0 + line)?;
        machines.push(Box::new(d));
        gauges.dozers.push(gauge);
    }
    Some(())
}

/// The four tractors and the twenty pickups.
fn driving(world: &mut World, (_, z0, base): At, (machines, gauges): Out) -> Option<()> {
    for j in 0..TRACTORS {
        let middle = z0 + FIELD + STRIP * (f64::from(j) + 0.5);
        let (t, gauge) = plough::tractor_on(
            world,
            base + 9 + j,
            middle,
            &plough::Fitted { powered: true, ..plough::Fitted::default() },
        )?;
        machines.push(Box::new(t));
        gauges.tractors.push(gauge);
    }
    for (n, z) in (0u32..).zip(LOOPS) {
        let lane = Lane { z: z0 + z, ends: ENDS, radius: RADIUS };
        let first = base + 200 + PER_LANE * n;
        for (id, (pickup, gauge)) in (first..).zip(mixed::round(world, lane, (first, PER_LANE))?) {
            machines.push(Box::new(pickup.unstopping().powered(world, id)?));
            gauges.pickups.push(gauge);
        }
    }
    Some(())
}

/// The ground: T1's strata, the haul roads' gravel along each trench, and the pickups' loops: paving under their turns,
/// loose gravel before it, wet clay between.
fn ground(sites: u32) -> MacroMap {
    let mut map = trench::ground();
    let gravel = map.add_strata(road());
    let mut layers = |over: SoilKind, deep: i64| {
        let m = |halves: i64| halves * PER_METER / 2;
        map.add_strata(Strata::new(&[(over, deep), (SoilKind::Clay, m(3) - deep), (SoilKind::Sand, m(2))]))
    };
    let (loose, clay) = (layers(SoilKind::Gravel, GRAVEL), layers(SoilKind::Clay, PER_METER / 2));
    let paved = map.add_strata(Strata::new(&[]));
    // Macro nodes are 2 m apart, 128 to a tile; the first site's first road lies across the ground's edge at z = 0.
    let node = |tile: i64, n: i64| 2.0 * f64_of(tile * 128 + n);
    let within = |[from, to]: [f64; 2], at: f64| (from..to).contains(&at);
    let deep = (0i64..).take(1 << 12).find(|&t| node(t, 0) >= SITE * f64::from(sites)).unwrap_or(0);
    for (tx, tz) in (-1..deep).flat_map(|tz| [(-1, tz), (0, tz)]) {
        let mut tile = MacroTile::filled(MacroCell::default());
        for (i, j) in (0i64..128).flat_map(|j| (0i64..128).map(move |i| (i, j))) {
            let (x, z) = (node(tx, i), node(tz, j));
            let across = z - SITE * libm::floor((z + 10.0) / SITE);
            let Some(c) = tile.cell_mut(i, j) else { continue };
            if z >= SITE * f64::from(sites) - 10.0 {
                continue;
            }
            if within(ROAD, x) && TRENCHES.iter().any(|t| within(VERGE, across - t)) {
                c.strata = gravel;
            } else if within([0.0, WET_X], x) && within([WET[0], WET[0] + WET[1]], across) {
                let end = x.min(WET_X - 2.0 - x);
                (c.strata, c.base_moisture) = match end {
                    e if e < PAVED => (paved, c.base_moisture),
                    e if e < LOOSE => (loose, c.base_moisture),
                    _ => (clay, CLAY),
                };
            }
        }
        map.set_tile(tx, tz, tile);
    }
    map
}

/// `n` as an `f64` (exact for the counts here).
fn f64_of(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from)
}
