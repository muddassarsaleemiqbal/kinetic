//! A light truck's tyre standing in the hole it has sunk in loam, shoved sideways: what its walls hold it by, against the wedge worked by hand.

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, Compliance, ExternalKind, JointDesc, JointKind, MassProperties, Material, Pose, RowSide,
    Settings, Shape, World,
};
use kn_terrain::{Terrain, Weather, sample};
use kn_terrain_contact::{PatchSample, ShearLocal};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{MacroMap, Strata};
use kn_tyre::size::{Designation, Generated};
use kn_units::{
    KilogramMetersSquared, Kilograms, Meters, NewtonSecondsPerMeter, Pascals, PascalsPerMeter, Radians, Seconds,
};

use super::super::GroundTyre;
use super::holds;

/// The load on the tyre, N, and its pressure, bar.
const LOAD: f64 = 6_000.0;
const BAR: f64 = 3.0;
/// The sideways speed it is shoved at, m/s.
const SHOVED: f64 = 0.02;

/// The wedge of a wheel 0.4 m in radius sunk 60 mm in soil of 5 kPa, 28° and 17.2 kN/m³. By hand: `N_q = 14.720`, `N_c = 25.803`, `K_pc = 19.70`,
/// `K_pγ = 49.80`; a chord of 0.4382 m by `5000 × 0.06 × 19.70 × 2/3 + ½ × 17200 × 0.06² × 49.80 × 8/15 = 4,763 N/m`: 2,087 N.
#[test]
fn a_walls_wedge_by_hand() {
    let (_, sample) = shoved(0);
    let shear =
        ShearLocal { cohesion: Pascals::new(5_000.0), friction: Radians::new(28.0_f64.to_radians()), ..sample.shear };
    let mut soil = PatchSample { shear, ..sample };
    soil.bearing.unit_weight = PascalsPerMeter::new(17_200.0);
    let force = holds(&soil, Meters::new(0.4), Meters::new(0.06)).value();
    assert!((force / 2_087.0 - 1.0).abs() < 0.002, "{force} N");
    assert_eq!(holds(&soil, Meters::new(0.4), Meters::new(0.0)).value(), 0.0);
}

fn body(w: &mut World, at: Pose) -> BodyId {
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let props = MassProperties {
        mass: Kilograms::new(20.0),
        inertia: [KilogramMetersSquared::new(0.6); 3],
        volume: shape.volume(),
    };
    let id = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, at).with_mass(props)).unwrap();
    w.set_group(id, 1);
    id
}

/// The tyre let down on flat loam over a second and stood on it for another half, then shoved along its axle for `steps` steps: each of
/// those steps' shove, its walls' share of it and how deep it stood, and what the ground under it was at the end.
fn shoved(steps: u32) -> (Vec<[f64; 3]>, PatchSample) {
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 125_000)])));
    let mut w = World::new(Settings::default());
    let size = Generated::from(&Designation::parse("LT265/75R16 123S").unwrap(), None).unwrap();
    let pressure = Pascals::from_bar(BAR);
    let centre = DVec3::new(0.0625, size.free.value(), 0.5);
    let at = Pose { position: centre, ..Pose::IDENTITY };
    let base = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::IDENTITY)).unwrap();
    w.set_group(base, 1);
    let [sled, fork, wheel] = [(); 3].map(|()| body(&mut w, at));
    let joint = |kind, axis| JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, axis);
    let slide = JointKind::Slider { limits: None };
    w.add_joint(base, sled, &JointDesc { anchor_parent: centre, ..joint(slide, DVec3::Z) }).unwrap();
    let damper = Compliance { linear_damping: NewtonSecondsPerMeter::new(6_000.0), ..Compliance::default() };
    w.add_joint(sled, fork, &joint(slide, DVec3::Y).with_compliance(damper)).unwrap();
    let hub = w.add_joint(fork, wheel, &joint(JointKind::Hinge { limits: None }, DVec3::Z)).unwrap();
    let mut tyre = GroundTyre::new(&mut w, (wheel, hub, 1), DVec3::Z, size, pressure).unwrap();
    let side = [RowSide::Body { body: sled, force: DVec3::Z, point: centre, moment: DVec3::ZERO }];
    let drive = |rate| ExternalKind::Bounded { cap: 1e7, slope: 0.0, rate };
    let shove = w.add_external_row(&side, drive(0.0)).unwrap();
    let mut read = Vec::new();
    for k in 0..360 + steps {
        let ramp = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (f64::from(k) / 240.0).min(1.0));
        let on = w.pose(fork).unwrap().position;
        w.apply_force(fork, DVec3::Y * -(ramp * LOAD - 400.0).max(0.0), on);
        assert!(w.set_external_row(shove, drive(if k < 360 { 0.0 } else { SHOVED })));
        assert!(tyre.prepare(&mut w, terrain.world()));
        w.step();
        tyre.finish(&w);
        if k >= 360 {
            let force = w.external_row_force(shove).unwrap();
            read.push([force, tyre.walls(&w).value().abs(), tyre.sinkage().value()]);
        }
        let commits = tyre.commits(&w, terrain.world());
        let _ = terrain.step(commits, &Weather::default(), Seconds::new(w.settings().step.value()));
    }
    let query = tyre.found.unwrap().query;
    (read, sample(terrain.world(), &query))
}

/// Shoved at 20 mm/s, the tyre gives by its carcass until its tread shears the soil and its wall breaks. The tread's shear is
/// `N tan φ` of its 6 kN, 3,190 N, and the soil's cohesion on some 0.05 m² of it; and the wall, `z` deep in loam of its reference strength, adds the wedge's: near half as much again.
#[test]
fn a_sunk_tyre_is_held_by_its_ruts_wall() {
    let (read, soil) = shoved(300);
    let [shove, walls, deep] = *read.last().unwrap();
    let radius = Generated::from(&Designation::parse("LT265/75R16 123S").unwrap(), None).unwrap().free;
    assert!((0.03..0.08).contains(&deep), "{deep} m");
    assert!(soil.side_rut_right.value() > deep, "the bank it leans on: {:?}", soil.side_rut_right);
    let hand = holds(&soil, radius, Meters::new(deep)).value();
    assert!((walls / hand - 1.0).abs() < 0.01, "{walls} N of {hand}");
    let shear = shove - walls;
    let friction = LOAD * libm::tan(soil.shear.friction.value());
    let cohesion = 0.05 * soil.shear.cohesion.value();
    assert!((shear / (friction + cohesion) - 1.0).abs() < 0.1, "{shear} N, {friction} and {cohesion}");
    assert!(walls > 0.35 * shear, "{walls} N beside {shear}");
}
