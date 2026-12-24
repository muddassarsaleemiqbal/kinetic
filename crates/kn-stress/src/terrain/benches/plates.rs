//! Bench 1 (`terrain.md` §9.2): a Bevameter's plate on each of the eight soils side by side, driven in, drawn back and
//! driven in again, the soil's pressure on it read beside Bekker's.
//!
//! Each plate is 0.3 m square (a Bevameter's smaller plate, Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.2) on
//! 3 m of its soil over bedrock, as wet as the bench is set. A ram drives it to 5 cm over 3 s, draws it back 2 cm and
//! drives it in again (the unloading and reloading of Wong 2008 §2.4), then on to 10 cm, past the depth the soil has
//! known, where the pressure follows Bekker's curve again until the soil fails in bearing. Beside it a second plate held
//! down at 50 kPa is drawn along the same soil, its shear read beside Janosi and Hanamoto's ([`super::shear`]).

use kn_physics::{Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::Strata;

use super::super::{Machine, Site};
use super::ground::{Band, banded};
use super::pick::Wetness;
use super::press::{Control, Spec, press};
use super::shear::shear;

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// The plate's side, m, and its depth over time: `(time, depth)`, s and m.
const PLATE: f64 = 0.3;
const DEPTHS: [(f64, f64); 5] = [(0.0, 0.0), (3.0, 0.05), (4.0, 0.03), (5.0, 0.05), (8.0, 0.10)];
/// The plates' spacing along z, m, and their place along x.
const SPACING: f64 = 4.0;
const X: f64 = 4.0;
/// How far along x the shear plate starts from the pressed one, m.
const APART: f64 = 2.0;

/// Bench 1, its soils as wet as `wet`.
pub(super) fn bench(wet: Wetness) -> Site {
    let saturation = f64::from(wet.byte()) / 255.0;
    let deep = |kind| Strata::new(&[(kind, 3 * PER_METER)]);
    let middle = |i: u32| SPACING * (f64::from(i) + 1.0);
    let bands = (0u32..)
        .zip(SoilKind::ALL)
        .map(|(i, kind)| Band { z: [middle(i) - 2.0, middle(i) + 2.0], strata: deep(kind), moisture: wet.byte() })
        .collect();
    let map = banded(deep(SoilKind::Loam), wet.byte(), bands);
    let mut world = World::new(Settings::default());
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    for (i, kind) in (0u32..).zip(SoilKind::ALL) {
        let spec = Spec {
            label: kind.name().to_owned(),
            kind,
            saturation,
            at: [X, middle(i)],
            size: [PLATE, PLATE],
            control: Control::Depth(DEPTHS.to_vec()),
        };
        if let Some(m) = press(&mut world, 100 + i, spec) {
            machines.push(Box::new(m));
        }
        if let Some(m) = shear(&mut world, 200 + i, kind, [X + APART, middle(i)]) {
            machines.push(Box::new(m));
        }
    }
    Site::new(world, Terrain::new(map), Weather::default(), machines)
}
