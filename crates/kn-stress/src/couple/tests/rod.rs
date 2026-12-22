//! A ram that lifts more than its rod can stand at full reach (`kn_couple_damage::RodColumn`).

use kn_couple_damage::RodColumn;
use kn_math::{DQuat, DVec3};
use kn_net::fluid::{Cylinder, HYDRAULIC_OIL, Orifice, Pump, Tank};
use kn_net::{Domain, Network, Node};
use kn_physics::{BodyDesc, JointDesc, JointId, JointKind, JointMotion, Material, Pose, Settings, World};
use kn_structure::Stepped;
use kn_units::{CubicMeters, CubicMetersPerRadian, Meters, Pascals, Seconds, SquareMeters};

use crate::rig::{Rig, cuboid};
use crate::{Coupled, DT_COUPLED, Stage};

/// The ram: 100 mm bore in a 115 mm barrel, a 28 mm rod of 500 MPa steel, 1.7 m from its foot to its gland, and the
/// reach it starts at. What it lifts, kg.
const BORE: f64 = 0.1;
const ROD: f64 = 0.028;
const YIELD: f64 = 500e6;
const BARREL: f64 = 1.7;
const REACH: f64 = 0.9;
const LOAD: f64 = 2_000.0;
/// How fast its pump lifts it, m/s, and turns, rad/s.
const LIFT: f64 = 0.03;
const TURNS: f64 = 100.0;

/// The ram with its load on it and its pump turning, its slider, and its rod.
fn ram() -> (Stage, JointId, RodColumn) {
    let mut world = World::new(Settings { step: Seconds::new(DT_COUPLED), substeps: 1, ..Settings::default() });
    let mut rig = Rig::new(&mut world, 1);
    let base = BodyDesc::fixed(cuboid(0.4, 0.2, 0.4), Material::STEEL, Pose::at(DVec3::Y * 0.1));
    let base = rig.world.add_body(&base).unwrap();
    let side = (LOAD / Material::STEEL.density.value()).cbrt();
    let load = rig.part(cuboid(side, side, side), Material::STEEL, DVec3::Y * (REACH + 1.0), DQuat::IDENTITY).unwrap();
    // A flywheel heavy enough to keep the pump's speed.
    let at = Pose::at(DVec3::X * 2.0 + DVec3::Y);
    let rotor = BodyDesc {
        angular_velocity: DVec3::X * TURNS,
        ..BodyDesc::dynamic(cuboid(0.2, 1.0, 1.0), Material::STEEL, at)
    };
    let rotor = rig.world.add_body(&rotor).unwrap();
    let limits = Some([Meters::new(0.0), Meters::new(1.5)]);
    let rod = JointDesc::new(JointKind::Slider { limits }, DVec3::Y * 0.1, DVec3::Y * -0.8, DVec3::Y);
    let slider = world.add_joint(base, load, &rod).unwrap();
    let hinge = JointKind::Hinge { limits: None };
    let shaft = JointDesc::new(hinge, DVec3::X * 2.0 + DVec3::Y * 0.9, DVec3::ZERO, DVec3::X);
    let shaft = world.add_joint(base, rotor, &shaft).unwrap();

    let mut c = Coupled::new(Network::<f64>::default());
    let [inlet, cap, annulus] = [(); 3].map(|()| c.net.node(Domain::Hydraulic));
    let room = [0.5, 0.3].map(CubicMeters::new);
    c.net.add(Tank::new(inlet, SquareMeters::new(0.5), room[0], room[1], HYDRAULIC_OIL));
    let area = core::f64::consts::PI * BORE * BORE / 4.0;
    let displacement = CubicMetersPerRadian::new(LIFT * area / TURNS);
    let pump = c.net.add(Pump::new(inlet, cap, displacement, 0.9, 0.0, Pascals::from_bar(250.0), TURNS));
    let size = [BORE, ROD, 1.5].map(Meters::new);
    let cylinder = c.net.add(Cylinder::new(cap, annulus, size[0], size[1], size[2], HYDRAULIC_OIL));
    c.net.add(Orifice::new(annulus, Node::REFERENCE, SquareMeters::new(5e-6), HYDRAULIC_OIL));
    c.link(shaft, pump);
    c.link(slider, cylinder);
    let column = Stepped {
        barrel: [BORE, 0.115].map(Meters::new),
        rod: Meters::new(ROD),
        lengths: [BARREL, 0.0].map(Meters::new),
        modulus: Pascals::new(210e9),
        yield_strength: Pascals::new(YIELD),
    };
    let mut stage = Stage::new(world);
    stage.nets.push(c);
    (stage, slider, RodColumn::new(column, slider, cylinder))
}

/// The slider's travel, m, and rate, m/s.
fn moves(stage: &Stage, slider: JointId) -> (f64, f64) {
    let Some(JointMotion::Sliding { travel, rate }) = stage.world.joint_motion(slider) else { panic!("no slider") };
    (travel.value(), rate.value())
}

/// Two tonnes, 19.6 kN, are more than the rod stands from 0.997 m out (its critical load there 22.2 kN, and curve c's
/// share of its squash load 19.6; the root of the two sines found outside the engine). Up to there it lifts them; there
/// it folds, its pump going on without it, and they come down on the fold's hinge, `M_p = f_y d³ / 6` = 1.83 kN·m:
/// after `s` they fall at `v² / 2 g = s − 4 (M_p / W L) (√(w₀² + s L / 2) − w₀)`, `w₀ = M_p / W`.
#[test]
fn a_ram_folds_at_the_reach_its_rod_buckles_at() {
    let (mut stage, slider, mut rod) = ram();
    // Its oil rings as the weight first comes on it: let it settle.
    let step = |stage: &mut Stage, rod: Option<&mut RodColumn>| {
        stage.step();
        let Stage { world, nets, .. } = stage;
        rod.is_some_and(|r| r.step(&mut nets[0].net, world))
    };
    for _ in 0..300 {
        step(&mut stage, None);
    }
    let mut steps = 0;
    while !step(&mut stage, Some(&mut rod)) {
        steps += 1;
        assert!(steps < 1_000, "never buckled, {:?}", moves(&stage, slider));
    }
    let (folded, rate) = moves(&stage, slider);
    assert!((folded / 0.997 - 1.0).abs() < 0.01, "folded {folded} m out");
    assert!((rate / LIFT - 1.0).abs() < 0.05, "{rate} m/s");
    let weight = LOAD * stage.world.settings().g().value();
    let held = rod.resistance().unwrap().value();
    let (hinge, length) = (YIELD * ROD.powi(3) / 6.0, BARREL + folded);
    for _ in 0..4000 {
        step(&mut stage, Some(&mut rod));
        let (at, rate) = moves(&stage, slider);
        if folded - at > 0.3 {
            let (s, first) = (folded - at, hinge / held);
            let took = 4.0 * hinge / length * ((first * first + s * length / 2.0).sqrt() - first);
            let hand = (2.0 * (weight * s - took) / LOAD).sqrt();
            assert!((-rate / hand - 1.0).abs() < 0.03, "{rate} m/s after {s} m, {hand} by hand");
            assert_eq!(stage.solve_faults(), (0, 0));
            return;
        }
    }
    panic!("held up {:?}", moves(&stage, slider));
}
