//! A shaft spinning on its own axis does not split the world's steps (`world/step.rs`, `turning`; `kn-articulation`,
//! `Link::spins_on_its_axis`).

use super::sixtieth;
use kn_math::{DQuat, DVec3};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters};

use super::{ground, joint_here};
use crate::{BodyDesc, Drive, JointKind, Material, Pose, Settings, Shape, World};

/// A 1 t steel frame hung as a pendulum from a fixed post, and on it, on a hinge about world z, a steel `shape`
/// placed `offset` from its hinge (in its own axes, its x along the hinge), driven by 5 N·m, at `height`. Stepped 1 s
/// at the default 240 Hz with one substep; the most substeps a step took and the shaft's own spin about z, rad/s.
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
    for _ in 0..240 {
        w.set_joint_drive(shaft, torque);
        w.step();
        most = most.max(w.substeps_last());
    }
    (most, w.velocity(rotor).map_or(f64::NAN, |v| v.1.z))
}

/// A rotor 0.1 m across and 0.2 m long on its own axis, driven by 5 N·m for 1 s, spins up to `τ t / I` (`I = m r² /
/// 2`, 12.3 kg: 0.0154 kg·m², 324 rad/s) within 1e-6 while its frame swings, and the world keeps its one substep a
/// step, though a joint turning that fast once split them. The same rotor touching the ground on its rim keeps
/// them too: its rim meets the ground where the normal through its axle does, whatever its angle (spike W). A bar
/// turning about one end at the same speed still splits them: its turn enters its frame's dynamics.
#[test]
fn a_rotor_spinning_on_its_axis_does_not_split_the_steps() {
    let rotor = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(0.05) };
    let (most, spin) = spun(rotor, DVec3::ZERO, 1.0);
    assert_eq!(most, 1, "split to {most} substeps");
    let m = core::f64::consts::PI * 0.05 * 0.05 * 0.2 * Material::STEEL.density.value();
    let expected = 5.0 / (0.5 * m * 0.05 * 0.05);
    assert!((spin / expected - 1.0).abs() < 1e-6, "{spin} rad/s, expected {expected}");
    let (touching, _) = spun(rotor, DVec3::ZERO, 0.049);
    assert_eq!(touching, 1, "touching the ground on its rim: {touching} substeps");
    let bar = Shape::cuboid(DVec3::new(0.04, 0.04, 0.2));
    let (bar, _) = spun(bar, DVec3::new(0.0, 0.0, 0.1), 1.0);
    assert!(bar > 1, "a bar turning about its end: {bar} substeps");
}

/// A free gyroscope precesses at `m g ℓ / (I_s ω)` (the fast top; Young and Freedman, *University Physics*, section
/// 10.7; Goldstein, *Classical Mechanics*, 3rd ed., section 5.7): a 10 kg steel-density disc 0.15 m in radius,
/// spinning at 400 rad/s on its axle in a gimbal (yaw about the vertical, then pitch about the horizontal, each gimbal
/// 0.5 kg with its centre on its pivot), its centre 25 mm out from the pitch pivot along its axle and raised 0.1 rad,
/// released from rest in yaw. Over 2 s at the default 240 Hz its yaw advances at the rate 0.0545 rad/s within
/// 0.5 % (the nutation it starts with lags it by about `Ω / ν`, under 0.01 %), and its energy never rises above its
/// start's by more than 1e-6 of it. The rotor is a spinning leaf: its angle splits no step, and its wobble on the
/// pitch gimbal bounds the free motion's step (spike W measured 0.00075 % and no gain at all).
#[test]
fn a_free_gyroscope_precesses_at_m_g_l_over_i_omega() {
    let mut w = World::new(Settings::default());
    let pivot = DVec3::new(0.0, 2.0, 0.0);
    let post = w
        .add_body(&BodyDesc::fixed(
            Shape::cuboid(DVec3::splat(0.05)),
            Material::STEEL,
            Pose::at(pivot - DVec3::Y * 0.2),
        ))
        .unwrap();
    let small = Shape::cuboid(DVec3::splat(0.04));
    let half_kg =
        Material { density: kn_units::KilogramsPerCubicMeter::new(0.5 / 0.04_f64.powi(3)), ..Material::STEEL };
    let yaw = w.add_body(&BodyDesc::dynamic(small, half_kg, Pose::at(pivot))).unwrap();
    let pitch = w.add_body(&BodyDesc::dynamic(small, half_kg, Pose::at(pivot))).unwrap();
    for b in [post, yaw, pitch] {
        w.set_group(b, 1);
    }
    let d = joint_here(&w, JointKind::Hinge { limits: None }, post, yaw, pivot, DVec3::Y);
    let yaw_joint = w.add_joint(post, yaw, &d).unwrap();
    let d = joint_here(&w, JointKind::Hinge { limits: None }, yaw, pitch, pivot, DVec3::Z);
    w.add_joint(yaw, pitch, &d).unwrap();
    let (r, thick, lever, raise) = (0.15, 0.02, 0.025, 0.1_f64);
    let disc_kg = 10.0;
    let rho = disc_kg / (core::f64::consts::PI * r * r * thick);
    let axle = DVec3::new(raise.cos(), raise.sin(), 0.0);
    let centre = pivot + axle * lever;
    let shape = Shape::Cylinder { half_length: Meters::new(thick / 2.0), radius: Meters::new(r) };
    let spin = 400.0;
    let mut desc = BodyDesc::dynamic(
        shape,
        Material { density: kn_units::KilogramsPerCubicMeter::new(rho), ..Material::STEEL },
        Pose::new(centre, DQuat::from_rotation_arc(DVec3::X, axle)),
    );
    desc.angular_velocity = axle * spin;
    let disc = w.add_body(&desc).unwrap();
    w.set_group(disc, 1);
    let d = joint_here(&w, JointKind::Hinge { limits: None }, pitch, disc, centre, axle);
    w.add_joint(pitch, disc, &d).unwrap();
    let energy = |w: &World| {
        let height: f64 = [(yaw, 0.5), (pitch, 0.5), (disc, disc_kg)]
            .iter()
            .map(|&(b, m)| m * 9.806_65 * w.pose(b).unwrap().position.y)
            .sum();
        w.kinetic_energy().value() + height
    };
    let e0 = energy(&w);
    let mut rise: f64 = 0.0;
    for _ in 0..120 {
        sixtieth(&mut w);
        rise = rise.max(energy(&w) - e0);
    }
    let Some(crate::JointMotion::Turning { angle, .. }) = w.joint_motion(yaw_joint) else { panic!("no yaw") };
    let i_s = 0.5 * disc_kg * r * r;
    let expected = disc_kg * 9.806_65 * lever / (i_s * spin);
    let rate = angle.value().abs() / 2.0;
    assert!((rate / expected - 1.0).abs() < 5e-3, "precessed at {rate} rad/s, expected {expected}");
    assert!(rise < 1e-6 * e0.abs(), "its energy rose {rise} J of {e0}");
}

/// A disc spinning at 400 rad/s on a hinge with stops at ±2 rad never passes a stop by more than 0.05 rad and comes to
/// rest against it: a hinge with stops reads its angle, so it is no spinning shaft and its steps stay short (spike W:
/// 6.7e-11 rad).
#[test]
fn a_spinning_hinge_does_not_pass_its_stop() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let at = DVec3::new(0.0, 2.0, 0.0);
    let post = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::at(at + DVec3::X)))
        .unwrap();
    let shape = Shape::Cylinder { half_length: Meters::new(0.01), radius: Meters::new(0.15) };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at));
    desc.angular_velocity = DVec3::X * 400.0;
    let disc = w.add_body(&desc).unwrap();
    let limits = Some([kn_units::Radians::new(-2.0), kn_units::Radians::new(2.0)]);
    let d = joint_here(&w, JointKind::Hinge { limits }, post, disc, at, DVec3::X);
    let joint = w.add_joint(post, disc, &d).unwrap();
    let mut most: f64 = 0.0;
    for _ in 0..60 {
        sixtieth(&mut w);
        let Some(crate::JointMotion::Turning { angle, .. }) = w.joint_motion(joint) else { panic!("no hinge") };
        most = most.max(angle.value().abs());
    }
    let Some(crate::JointMotion::Turning { rate, .. }) = w.joint_motion(joint) else { panic!("no hinge") };
    assert!(most < 2.05, "the disc reached {most} rad against its 2 rad stop");
    assert!(rate.value().abs() < 1e-3, "the disc still turns at {} rad/s", rate.value());
}
