//! Bench 2 (`terrain.md` §9.2): T2's test-wheel vehicle round a short loop on each of five grounds, passing its own
//! ruts every lap, so the multi-pass hardening of each soil shows lap by lap.
//!
//! The grounds lie in strips 16 m wide across z: sand, loam, heavy clay at 40 % moisture (Wong 2008, Table 2.3, the
//! mud of T2, `mud::MUD`, whatever the bench's wetness), peat over clay and snow over loam, the others as wet as the
//! bench is set. Each vehicle is T2's (§146, on §161's flotation wheels), round a loop of two 32 m straights and half
//! circles of 4 m, its ideal drives as plan 1.10 has them until the tyres and machines of 1d and 1e.

use kn_physics::{Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::Strata;

use super::super::{Machine, Site, mud};
use super::ground::{Band, banded};
use super::pick::Wetness;

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// A strip's width along z, m, and the loops' straights along x and their half circles' radius, m.
const STRIP: f64 = 16.0;
const ENDS: [f64; 2] = [8.0, 40.0];
const RADIUS: f64 = 4.0;

/// Bench 2, its grounds but the mud as wet as `wet`.
pub(super) fn bench(wet: Wetness) -> Site {
    let m = |x: i64| x * PER_METER;
    let grounds = [
        ("sand", Strata::new(&[(SoilKind::Sand, m(3))]), wet.byte()),
        ("loam", Strata::new(&[(SoilKind::Loam, m(3))]), wet.byte()),
        ("clay mud", Strata::new(&[(SoilKind::Clay, m(3))]), mud::MUD),
        ("peat", Strata::new(&[(SoilKind::Peat, m(1)), (SoilKind::Clay, m(2))]), wet.byte()),
        ("snow", Strata::new(&[(SoilKind::Snow, m(1) / 2), (SoilKind::Loam, m(2))]), wet.byte()),
    ];
    let middle = |i: u32| STRIP * (f64::from(i) + 0.5);
    let mut world = World::new(Settings::default());
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    let mut bands = Vec::new();
    for (i, (label, strata, moisture)) in (0u32..).zip(grounds) {
        bands.push(Band { z: [STRIP * f64::from(i), STRIP * f64::from(i + 1)], strata, moisture });
        if let Some(v) = mud::looping(&mut world, 300 + i, format!("{label}: "), middle(i), ENDS, RADIUS) {
            machines.push(Box::new(v));
        }
    }
    let map = banded(Strata::new(&[(SoilKind::Loam, m(3))]), wet.byte(), bands);
    Site::new(world, Terrain::new(map), Weather::default(), machines)
}
