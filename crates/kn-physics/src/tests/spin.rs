//! A shaft spinning on its own axis does not split the world's steps (`world/step.rs`, `turning`; `kn-articulation`,
//! `Link::spins_on_its_axis`).

use kn_math::{DQuat, DVec3};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters};

use super::{ground, joint_here};
use crate::{BodyDesc, Drive, JointKind, Material, Pose, Settings, Shape, World};

/// A 1 t steel frame hung as a pendulum from a fixed post, and on it, on a hinge about world z, a steel `shape`
/// placed `offset` from its hinge (in its own axes, its x along the hinge), driven by 5 N·m, at `height`. Stepped 1 s
/// at 60 Hz with 4 substeps; the most substeps a step took and the shaft's own spin about z, rad/s.
fn spun(shape: Shape, offset: DVec3, height: f64) -> (usize, f64) {
    let mut w = World::new(Settings::default());
    ground(&mut w);
    let post = Shape::cuboid(DVec3::splat(0.2));
    let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::Y * 3.0))).unwrap();
    let frame = Shape::cuboid(DVec3::new(0.5, 1.6, 0.16));
    let frame = w.add_body(&BodyDesc::dynamic(frame, Material::STEEL, Pose::at(DVec3::new(0.0, 2.2, 0.0)))).unwrap();
    let d = joint_here(&w, JointKind::Hinge { limits: None }, post, frame, DVec3::Y * 3.0, DVec3::Z);
    w.add_joint(post, frame, &d).unwrap();
    let hub = DVec3::new(0.0, height, 0.45);
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let rotor = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(hub + turn * offset, turn))).unwrap();
    w.set_group(rotor, 1);
    w.set_group(frame, 1);
    let d = joint_here(&w, JointKind::Hinge { limits: None }, frame, rotor, hub, DVec3::Z);
    let shaft = w.add_joint(frame, rotor, &d).unwrap();
    let torque = Drive::Torque { torque: NewtonMeters::new(5.0), damping: NewtonMeterSecondsPerRadian::new(0.0) };
    let mut most = 0;
    for _ in 0..60 {
        w.set_joint_drive(shaft, torque);
        w.step();
        most = most.max(w.substeps_last());
    }
    (most, w.velocity(rotor).map_or(f64::NAN, |v| v.1.z))
}

/// A rotor 0.1 m across and 0.2 m long on its own axis, driven by 5 N·m for 1 s, spins up to `τ t / I` (`I = m r² /
/// 2`, 12.3 kg: 0.0154 kg·m², 324 rad/s) within 1e-6 while its frame swings, and the world keeps its 4 substeps a
/// step, though a joint turning that fast once split them 6 ways. The same rotor touching the ground, and a bar
/// turning about one end at the same speed, still split them: a contact reads where the rotor has turned, and the
/// bar's turn enters its frame's dynamics.
#[test]
fn a_rotor_spinning_on_its_axis_does_not_split_the_steps() {
    let rotor = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(0.05) };
    let (most, spin) = spun(rotor, DVec3::ZERO, 1.0);
    assert_eq!(most, 4, "split to {most} substeps");
    let m = core::f64::consts::PI * 0.05 * 0.05 * 0.2 * Material::STEEL.density.value();
    let expected = 5.0 / (0.5 * m * 0.05 * 0.05);
    assert!((spin / expected - 1.0).abs() < 1e-6, "{spin} rad/s, expected {expected}");
    let (touching, _) = spun(rotor, DVec3::ZERO, 0.049);
    assert!(touching > 4, "touching the ground: {touching} substeps");
    let bar = Shape::cuboid(DVec3::new(0.04, 0.04, 0.2));
    let (bar, _) = spun(bar, DVec3::new(0.0, 0.0, 0.1), 1.0);
    assert!(bar > 4, "a bar turning about its end: {bar} substeps");
}
