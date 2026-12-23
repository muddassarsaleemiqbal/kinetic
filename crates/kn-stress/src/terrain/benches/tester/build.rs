//! Bench 2's grounds, and the tyre, the tracks and the carriages over them.

use kn_couple_dust::{Dirt, Panel};
use kn_couple_traction::{GroundTyre, Life};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, JointKind, MassProperties, Material, Pose, RowSide, Settings, Shape,
    World,
};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{GRAVITY, Strata};
use kn_tyre::size::{Designation, Generated};
use kn_units::{Kelvin, KilogramMetersSquared, Kilograms, Meters, Pascals};

use super::setting::{Dials, Setting};
use super::{Foot, Pass, RUN, Stage, Tester};
use crate::rig::Rig;
use crate::terrain::benches::ground::{Band, banded};
use crate::terrain::benches::pick::Wetness;
use crate::terrain::{Machine, Site, mud};
use crate::traction::crawler::{Undercarriage, body, box_inertia};
use crate::traction::excavator::machine::SPEC;

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// A strip's width, m.
const STRIP: f64 = 16.0;
/// The breeze that carries their dust off, m/s.
const BREEZE: DVec3 = DVec3::new(0.7, 0.0, 1.8);
/// The lanes of the tyre and of the tracks: the first one's middle in its strip, each one's step to the next, and how many.
const LANES: [(f64, f64, u32); 2] = [(1.0, 1.25, 4), (8.4, 4.4, 2)];
/// The tyre: a 120 kW tractor's rear one, its wheel's mass with its liquid, kg, and its carriage's, m and kg.
const TYRE: &str = "650/65R38 157D";
const WHEEL: f64 = 950.0;
const FRAME: (DVec3, f64) = (DVec3::new(1.2, 0.3, 0.3), 400.0);
/// How high over a carriage's middle the plate lies that its dust comes down on, m.
const PLATE: f64 = 0.45;
/// The crawler's hull, m and kg.
const HULL: (DVec3, f64) = (DVec3::new(4.0, 0.7, 2.9), 6000.0);

/// The six rows that hold a carriage at `at`, holding nothing yet.
fn guides(world: &mut World, body: BodyId, at: DVec3) -> Option<[ExternalRowId; 6]> {
    let mut row = |force: DVec3, moment: DVec3| {
        let side = [RowSide::Body { body, force, point: at, moment }];
        world.add_external_row(&side, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).ok()
    };
    let none = DVec3::ZERO;
    Some([
        row(DVec3::Y, none)?,
        row(DVec3::X, none)?,
        row(DVec3::Z, none)?,
        row(none, DVec3::X)?,
        row(none, DVec3::Y)?,
        row(none, DVec3::Z)?,
    ])
}

/// The tyre under its carriage with its middle at (x, z), numbered `id`: the carriage, the tyre, the carriage's height
/// and the whole's mass, kg.
fn tyre(world: &mut World, id: u32, [x, z]: [f64; 2]) -> Option<(BodyId, Foot, f64, f64)> {
    let size = Generated::from(&Designation::parse(TYRE)?, None)?;
    let r = size.free.value();
    let (frame, mass) = FRAME;
    let height = 2.0 * r + 0.25;
    let carriage = body(world, (mass, frame), box_inertia(mass, frame), Pose::at(DVec3::new(x, height, z)), id)?;
    // A cylinder lies along its own x; the wheel's axle lies across.
    let shape = Shape::Cylinder { half_length: Meters::new(0.5 * size.width.value()), radius: Meters::new(r) };
    let spin = WHEEL * (0.8 * r) * (0.8 * r);
    let props = MassProperties {
        mass: Kilograms::new(WHEEL),
        inertia: [spin, 0.5 * spin, 0.5 * spin].map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let rubber = Material::RUBBER;
    let pose = Pose::new(DVec3::new(x, r, z), DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2));
    let wheel = world.add_body(&BodyDesc::dynamic(shape, rubber, pose).with_mass(props)).ok()?;
    world.set_group(wheel, id);
    let free = JointKind::Hinge { limits: None };
    let hub = Rig::new(world, id).joint(free, carriage, wheel, pose.position, DVec3::Z)?;
    let pressure = Pascals::new(1e5 * Setting::FIRST.bar);
    let mut tyre = GroundTyre::new(world, (wheel, hub, id), DVec3::X, size, pressure).ok()?;
    tyre.tyre_mut().live(Life::new(&size, pressure, Kelvin::STANDARD_AMBIENT));
    Some((carriage, Foot::Tyre(Box::new(tyre), hub, r), height, mass + WHEEL))
}

/// The tracks under their hull with its middle at (x, z), numbered `id`, as [`tyre`].
fn tracks(world: &mut World, id: u32, [x, z]: [f64; 2]) -> Option<(BodyId, Foot, f64, f64)> {
    let (hull, mass) = HULL;
    let height = 0.5 * hull.y + SPEC.drop;
    let pose = Pose::at(DVec3::new(x, height, z));
    let carriage = body(world, (mass, hull), box_inertia(mass, hull), pose, id)?;
    let whole = mass + 2.0 * SPEC.sprocket;
    let gear = Undercarriage::new(world, (carriage, pose, hull.y), (SPEC, whole * GRAVITY), id)?;
    Some((carriage, Foot::Tracks(Box::new(gear)), height, whole))
}

/// The fields' wetness: dry; at 18 %, halfway between Wong's two rows for sandy loam (15 % and 22 %), a field after rain;
/// and at the wetter row.
const fn damp(wet: Wetness) -> u8 {
    match wet {
        Wetness::Dry => 64,
        Wetness::Moist => 115,
        Wetness::Saturated => 166,
    }
}

/// A strip's ground: what it is called, its layers and how wet it is.
pub(super) type Strip = (&'static str, Strata, u8);

/// The five grounds, all but the mud as wet as `wet`.
pub(super) fn grounds(wet: Wetness) -> [Strip; 5] {
    let m = |tenths: i64| tenths * PER_METER / 10;
    let wet = damp(wet);
    [
        ("sand", Strata::new(&[(SoilKind::Sand, m(30))]), wet),
        ("loam", Strata::new(&[(SoilKind::Loam, m(30))]), wet),
        ("clay mud", Strata::new(&[(SoilKind::Clay, m(30))]), mud::MUD),
        ("peat", Strata::new(&[(SoilKind::Peat, m(10)), (SoilKind::Clay, m(20))]), wet),
        ("snow", Strata::new(&[(SoilKind::Snow, m(2)), (SoilKind::Loam, m(28))]), wet),
    ]
}

/// Bench 2, its grounds but the mud as wet as `wet`, and the dials its testers are set by.
pub(in crate::terrain::benches) fn bench(wet: Wetness) -> (Site, Dials) {
    over(&grounds(wet))
}

/// A tyre and a crawler on each of `grounds`, side by side.
pub(super) fn over(grounds: &[Strip]) -> (Site, Dials) {
    let dials = Dials::new();
    let mut world = World::new(Settings::default());
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    let mut bands = Vec::new();
    for (i, (label, strata, moisture)) in (0u32..).zip(grounds) {
        let strip = STRIP * f64::from(i);
        bands.push(Band { z: [strip, strip + STRIP], strata: strata.clone(), moisture: *moisture });
        for (k, (lanes, foot)) in (0u32..).zip(LANES.into_iter().zip(["a tyre", "tracks"])) {
            let at = [RUN[0], strip + lanes.0];
            let id = 300 + 10 * i + k;
            let made = if k == 0 { tyre(&mut world, id, at) } else { tracks(&mut world, id, at) };
            let Some((carriage, feet, height, mass)) = made else { continue };
            let Some(rows) = guides(&mut world, carriage, DVec3::new(at[0], height, at[1])) else { continue };
            machines.push(Box::new(Tester {
                name: format!("{foot} on {label}"),
                carriage,
                foot: feet,
                rows,
                setting: Setting::FIRST,
                strip,
                lanes,
                height,
                weight: mass * GRAVITY,
                stage: Stage::Run,
                lane: 0,
                pass: 0,
                speed: 0.0,
                time: 0.0,
                read: Vec::new(),
                now: Pass::default(),
                dirt: Dirt::new(vec![Panel::new(Pose::at(DVec3::Y * PLATE), [2.0, 1.0].map(Meters::new))]),
                dials: Some(dials.clone()),
            }));
        }
    }
    let firm = Strata::new(&[(SoilKind::Loam, 3 * PER_METER)]);
    let map = banded(firm, damp(Wetness::Moist), bands);
    (Site::new(world, Terrain::new(map), Weather::default(), machines).dusty(BREEZE), dials)
}
