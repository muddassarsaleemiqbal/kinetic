use core::f64::consts::{PI, TAU};

use kn_engine::crank::Balance;
use kn_engine::spec::{Cycle, Layout, cylinders};
use kn_math::DQuat;
use kn_physics::{
    BodyDesc, Drive, JointDesc, JointId, JointKind, MassProperties, Material, Mount, Mounting, Settings, Shape,
};
use kn_units::{KilogramMetersSquared, Kilograms, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonsPerMeter, Seconds};

use super::*;

const DT: f64 = 1.0 / 240.0;
/// A 4.5 L diesel's block: 450 kg, its moments about its crank's axis, up and across, kg·m² (estimates of its size).
const MASS: f64 = 450.0;
const INERTIA: [f64; 3] = [18.0, 40.0, 38.0];
/// The mounts' half length and half breadth, m.
const REACH: [f64; 2] = [0.35, 0.28];

fn body(world: &mut World, mass: f64, inertia: [f64; 3], pose: Pose) -> BodyId {
    let shape = Shape::cuboid(DVec3::new(0.7, 0.4, 0.4));
    let props = MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let id = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)).unwrap();
    world.set_group(id, 1);
    id
}

/// The block, its crank along world x at its centre of mass, on four mounts level with it that heave it at `heave` Hz
/// with a loss of `loss` there; a fixed frame above.
fn rig(heave: f64, loss: f64, gravity: DVec3) -> (World, EngineBlock, JointId) {
    let mut world = World::new(Settings { step: Seconds::new(DT), gravity, ..Settings::default() });
    let frame = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y * 2.0));
    let frame = world.add_body(&frame).unwrap();
    world.set_group(frame, 1);
    let block = body(&mut world, MASS, INERTIA, Pose::IDENTITY);
    let omega = TAU * heave;
    let k = MASS * omega * omega / 4.0;
    let [a, b] = REACH;
    let mounts = [(a, b), (a, -b), (-a, b), (-a, -b)].map(|(x, z)| {
        let at = DVec3::new(x, -2.0, z);
        Mount::rubber(at, NewtonsPerMeter::new(k), NewtonsPerMeter::new(0.5 * k), loss, omega)
    });
    let joint = world.add_mounting(frame, block, &Mounting::new(&mounts).unwrap()).unwrap();
    (world, EngineBlock { body: block, crank: Pose::IDENTITY }, joint)
}

/// The amplitude of `f` at `hz`, its samples a step apart.
fn amplitude(samples: &[f64], hz: f64) -> f64 {
    let (mut re, mut im, mut t) = (0.0, 0.0, 0.0_f64);
    for x in samples {
        re += x * (TAU * hz * t).cos();
        im += x * (TAU * hz * t).sin();
        t += DT;
    }
    2.0 * re.hypot(im) / f64::from(u32::try_from(samples.len()).unwrap())
}

/// Each part of a wrench turns or moves the block its own way: over one step the block gains the force's impulse over
/// its mass and the couple's over its inertia about that axis.
#[test]
fn a_wrench_pushes_and_rocks_the_block() {
    let wrench = Wrench { roll: 900.0, lateral: 90.0, vertical: -180.0, pitch: 76.0, yaw: -40.0 };
    let (mut world, block, _) = rig(1e-3, 0.0, DVec3::ZERO);
    block.shake(&mut world, &wrench);
    world.step();
    let (v, w) = world.velocity(block.body).unwrap();
    let want = (DVec3::new(0.0, -180.0, 90.0) * DT / MASS, DVec3::new(0.0, -40.0 / 40.0, 76.0 / 38.0) * DT);
    assert!((v - want.0).length() < 1e-6 * want.0.length(), "{v} against {}", want.0);
    assert!((w - want.1).length() < 1e-6 * want.1.length(), "{w} against {}", want.1);
}

/// ENG-06 on its mounts: an inline four without balance shafts at 1,500 rpm shakes its block at 50 Hz with
/// `4 m r λ ω²`, and mounts that carry it at 10 Hz with a loss of 0.1 pass the frame Den Hartog's transmissibility of
/// it, `√(1 + (2 ζ g)²) / √((1 − g²)² + (2 ζ g)²)` with `g` = 5 and `ζ` = 0.05 (a viscous damper's), times the step's own
/// share, within 1 %. A step holds its mean force, so the block's speed is right at each step's end and its place is
/// the trapezoid's sum of it: `x / tan x` of a swing that turns `2 x` a step, 0.85 at 50 Hz and 240 steps a second.
/// With balance shafts, next to none.
#[test]
fn eng_06_the_mounts_isolate_an_inline_fours_shaking() {
    let (crank, rod, mass) = (0.0615, 0.203, 2.2);
    let omega = 1500.0 * PI / 30.0;
    let four = cylinders(Layout::Inline, 4, Cycle::FourStroke).unwrap();
    let passed = |shafts| {
        let balance = Balance::new(&four, mass, [crank, rod, 0.13], shafts);
        let (mut world, block, joint) = rig(10.0, 0.1, DVec3::ZERO);
        let (mut theta, mut felt) = (0.0, Vec::new());
        for step in 0..960 {
            let next = theta + omega * DT;
            block.shake(&mut world, &balance.reaction(theta, next, omega, 0.0));
            theta = next;
            world.step();
            if step >= 720 {
                felt.push(world.mount_forces(joint).iter().map(|f| f.force.y).sum::<f64>());
            }
        }
        amplitude(&felt, 50.0)
    };
    let shaking = 4.0 * mass * crank * (crank / rod) * omega * omega;
    let (g, z) = (5.0_f64, 0.05);
    let share = (1.0 + (2.0 * z * g).powi(2)).sqrt() / ((1.0 - g * g).powi(2) + (2.0 * z * g).powi(2)).sqrt();
    let half = 0.5 * TAU * 50.0 * DT;
    let hand = shaking * share * half / half.tan();
    let (bare, balanced) = (passed(false), passed(true));
    println!("shaking {shaking:.0} N; through the mounts {bare:.1} N, hand {hand:.1} N; balanced {balanced:.2e} N");
    assert!((bare / hand - 1.0).abs() < 0.01, "{bare} against {hand}");
    assert!(balanced < 1e-3 * bare, "{balanced}");
}

/// A crank on a hinge in the block, driven at 400 N·m by the engine and held by what it drives: the block leans back
/// against its mounts by `φ = τ / k_roll`, `k_roll = 4 k b²` (and the mounts' shear at no height), within 1 %, against
/// the crank's way of turning.
#[test]
fn the_block_leans_by_the_torque_it_delivers() {
    let torque = 400.0;
    let (mut world, block, joint) = rig(8.0, 1.0, DVec3::ZERO);
    let rotor = body(&mut world, 60.0, [1.6, 2.0, 2.0], Pose::IDENTITY);
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    let crank = world.add_joint(block.body, rotor, &hinge).unwrap();
    for _ in 0..960 {
        world.set_joint_drive(
            crank,
            Drive::Torque { torque: NewtonMeters::new(torque), damping: NewtonMeterSecondsPerRadian::new(0.0) },
        );
        // The load's torque on the crank, from outside the engine: two forces a metre apart.
        world.apply_force(rotor, DVec3::Y * -torque, DVec3::NEG_Z * 0.5);
        world.apply_force(rotor, DVec3::Y * torque, DVec3::Z * 0.5);
        world.step();
    }
    let omega = TAU * 8.0;
    let roll = torque / (MASS * omega * omega * REACH[1] * REACH[1]);
    let pose = world.pose(block.body).unwrap();
    let leaned = kn_math::rotation_vector(pose.rotation * DQuat::IDENTITY).x;
    println!("leaned {:.3}°, hand {:.3}°", leaned.to_degrees(), -roll.to_degrees());
    assert!((leaned / -roll - 1.0).abs() < 0.01, "{leaned} against {}", -roll);
    assert_eq!(world.mount_forces(joint).len(), 4);
}
