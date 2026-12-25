//! Scene T6 (`terrain.md` §7.1): a construction site with every machine at once, under a passing band of rain; `k`
//! such sites side by side at scale `k`.
//!
//! Each machine is the rig its own scene built, on one ground, 0.5 m of loam over 1 m of clay over 1 m of sand on
//! bedrock (T1's), in bands across the site:
//! - four excavators digging T1's 100 m trenches 12 m apart, each loading its dump truck, which hauls the soil to its
//!   tip past the trench's end (`hauler`);
//! - four dozers each pushing T3's 50 m³ heap 40 m and back, in lanes 24 m apart;
//! - four tractors ploughing T4's strips of a field pressed by earlier traffic;
//! - twenty of T2's 2 t vehicles round two of T2's loops in mud, the ground there as wet as T2's (saturation 0.88).
//!
//! The rain is a band 60 m wide moving east at 1 m/s, its leading edge starting 60 m in, raining 2.1e-6 m/s (7.6
//! mm/h, the American Meteorological Society's *Glossary of Meteorology* boundary of heavy rain) on the dry ground. What
//! the ground cannot take in stands as water (`terrain.md` §3.6): on clay, once a trench is down to it, not on loam.
//! The rain cannot yet turn loam to mud: water soaking in raises a cell's saturation only once the soils' porosity and
//! wetting depth have cited numbers (issue #109), so the mud is the ground's own, as in T2.
//!
//! The excavators' hydraulics (`kn-net`) and the vehicles' engines come with the machines of 1e; until then every rig
//! drives ideally, as plan 1.10 has it, and T6 is run again with real engines and hydraulics in plan 1.19.

use kn_physics::{Settings, World};
use kn_terrain::{Front, Terrain, Weather};
use kn_terrain_soil::Ledger;
use kn_terrain_world::{MacroCell, MacroMap, MacroTile};
use kn_units::{Meters, MetersPerSecond};

use super::{Machine, Site, dozer, hauler, mud, tillage, trench};

/// One site's depth along z, m: its bands, and room between sites.
pub(crate) const SITE: f64 = 320.0;
/// The bands' places along z from a site's edge, m: the four trenches, the four dozers' lanes, the ploughed field
/// and the two mud loops.
pub(crate) const TRENCHES: [f64; 4] = [0.0, 12.0, 24.0, 36.0];
pub(crate) const LANES: [f64; 4] = [64.0, 88.0, 112.0, 136.0];
pub(crate) const FIELD: f64 = 160.0;
pub(crate) const TRACTORS: u32 = 4;
pub(crate) const LOOPS: [f64; 2] = [260.0, 290.0];
/// The wet ground: from this far along z, this deep, and 200 m along x from x = 0.
pub(crate) const WET: [f64; 2] = [240.0, 70.0];
pub(crate) const WET_X: f64 = 200.0;
/// The rain band: its width and leading edge at the start, m, its speed east, m/s, and its rain, m/s.
const BAND: f64 = 60.0;
pub(crate) const DRIFT: f64 = 1.0;
const RAIN: f64 = 2.1e-6;
/// Each site's machines are numbered from a multiple of this, so no two tools share a number.
const NUMBERS: u32 = 10_000;

/// The band of rain at its start.
pub(crate) fn rain() -> Weather {
    let band = Front { lead: Meters::new(BAND), width: Meters::new(BAND), rain: MetersPerSecond::new(RAIN) };
    Weather { front: Some(band), ..Weather::default() }
}

/// The ground: T1's strata everywhere, the mud bands of `sites` sites as wet as T2's.
fn ground(sites: u32) -> MacroMap {
    let mut map = trench::ground();
    // Macro nodes are 2 m apart, 128 to a tile.
    let nodes = |m: f64| (0i64..).take(1 << 20).find(|&n| 2.0 * f64_of(n) >= m).unwrap_or(0);
    let (deep, wide) = (nodes(SITE * f64::from(sites)), nodes(WET_X));
    for tz in 0..=deep / 128 {
        let mut tile = MacroTile::filled(MacroCell::default());
        for j in 0i64..128 {
            let z = 2.0 * f64_of(tz * 128 + j);
            let wet = libm::fmod(z, SITE);
            if z >= SITE * f64::from(sites) || !(WET[0]..WET[0] + WET[1]).contains(&wet) {
                continue;
            }
            for i in 0..wide.min(128) {
                if let Some(c) = tile.cell_mut(i, j) {
                    c.base_moisture = mud::MUD;
                }
            }
        }
        map.set_tile(0, tz, tile);
    }
    map
}

/// Scene T6 at scale `k`: `k` sites side by side along z.
#[must_use]
pub fn scene(k: u32) -> Site {
    let sites = k.max(1);
    let mut world = World::new(Settings::default());
    // Each machine on the solver that fits it (decision §1467).
    world.set_machine_solver(true);
    let map = ground(sites);
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    let (mut trenches, mut lanes, mut fields) = (Vec::new(), Vec::new(), Vec::new());
    for site in 0..sites {
        let z0 = SITE * f64::from(site);
        let base = NUMBERS * site;
        for (n, line) in (1u32..).zip(TRENCHES) {
            trenches.push(z0 + line);
            let Some(dig) = trench::excavator(&mut world, base + n, z0 + line) else { continue };
            if let Some(c) = hauler::crew(&mut world, dig, base + 30 + n) {
                machines.push(Box::new(c));
            }
        }
        for (n, line) in (5u32..).zip(LANES) {
            lanes.push(z0 + line);
            if let Some(d) = dozer::dozer(&mut world, &map, base + n, z0 + line) {
                machines.push(Box::new(d));
            }
        }
        let tractor = tillage::tractor();
        for j in 0..TRACTORS {
            let middle = z0 + FIELD + tillage::STRIP * (f64::from(j) + 0.5);
            if let Some(r) = tillage::strip(&mut world, base + 9 + j, &tractor, middle, tillage::STRIP) {
                machines.push(Box::new(r));
            }
        }
        fields.push((z0 + FIELD, tillage::STRIP * f64::from(TRACTORS)));
        for (n, z) in (0u32..).zip(LOOPS) {
            for v in mud::lane(&mut world, base + 200 + 10 * n, z0 + z) {
                machines.push(Box::new(v));
            }
        }
    }
    let mut terrain = Terrain::new(map);
    trench::pit(&mut terrain, &trenches);
    let placed: Ledger = dozer::heap(&mut terrain, &lanes);
    tillage::press_fields(&mut terrain, &fields);
    Site::new(world, terrain, rain(), machines).with_placed(placed).drifting(DRIFT)
}

/// `n` as an `f64` (exact for the counts here).
fn f64_of(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from)
}
