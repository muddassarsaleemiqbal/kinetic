//! Slender ball-jointed links under heavy loads (the round 20 review, finding 4): a link held only by balls carries
//! no moment about its own axis, so nothing may change its spin about it, however its carrier turns (Goldstein,
//! *Classical Mechanics*, 3rd ed., section 5.1). Its articulated inertia across its axis is the load's, a million
//! times its own about it, and the momenta's remap through a conditioned solve left a share of the carrier's spin in it.

use kn_math::DVec3;
use kn_units::Meters;

use super::joint_here;
use crate::{BodyDesc, BodyId, JointKind, Material, Pose, Settings, Shape, World};

/// A 0.4 m steel carrier hinged to the world about the vertical at 1.2 m, a 5 mm square, 1 m steel rod (0.196 kg)
/// hung from its underside on a ball, and a 1,000 kg steel sphere (0.312 m) on a ball at the rod's foot, in no gravity.
/// Returns the world, the carrier and the rod.
fn hung_rod() -> (World, BodyId, BodyId) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let base = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::Y * 1.6)))
        .unwrap();
    let carrier = w
        .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), Material::STEEL, Pose::at(DVec3::Y * 1.2)))
        .unwrap();
    let hinge = joint_here(&w, JointKind::Hinge { limits: None }, base, carrier, DVec3::Y * 1.4, DVec3::Y);
    w.add_joint(base, carrier, &hinge).unwrap();
    let rod = w
        .add_body(&BodyDesc::dynamic(
            Shape::cuboid(DVec3::new(0.005, 1.0, 0.005)),
            Material::STEEL,
            Pose::at(DVec3::Y * 0.5),
        ))
        .unwrap();
    let top = joint_here(&w, JointKind::Ball, carrier, rod, DVec3::Y, DVec3::Y);
    w.add_joint(carrier, rod, &top).unwrap();
    let r = f64::cbrt(1000.0 / (Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI));
    let load = w
        .add_body(&BodyDesc::dynamic(
            Shape::Sphere { radius: Meters::new(r) },
            Material::STEEL,
            Pose::at(DVec3::Y * -r),
        ))
        .unwrap();
    let foot = joint_here(&w, JointKind::Ball, rod, load, DVec3::ZERO, DVec3::Y);
    w.add_joint(rod, load, &foot).unwrap();
    (w, carrier, rod)
}

/// The carrier is turned up from rest to about 0.2 rad/s over a second by a couple about the vertical, as a crane
/// slews its jib. The rod keeps its own spin about its axis at zero, within 1e-9 rad/s, at every step: the review
/// found the conditioned remap would leave it 81 % of each substep's change in the carrier's spin.
#[test]
fn a_slender_rod_under_a_heavy_load_keeps_its_own_spin() {
    let (mut w, carrier, rod) = hung_rod();
    // The couple: 0.2 rad/s in 1 s on the carrier's 10.0 kg·m² about the vertical (hinged, the rod and load turn
    // about their own axis only through the balls, which carry no moment).
    for step in 0..240 {
        let at = w.pose(carrier).unwrap().position;
        let push = DVec3::X * 5.0;
        w.apply_force(carrier, push, at + DVec3::Z * 0.2);
        w.apply_force(carrier, -push, at - DVec3::Z * 0.2);
        w.step();
        let axis = w.pose(rod).unwrap().rotation * DVec3::Y;
        let spin = w.velocity(rod).unwrap().1.dot(axis);
        assert!(spin.abs() <= 1e-9, "step {step}: the rod turns at {spin:.3e} rad/s about its own axis");
    }
    let turning = w.velocity(carrier).unwrap().1.y;
    assert!(turning > 0.1, "the carrier turned only {turning} rad/s");
}

/// A body's momentum and angular momentum about the origin, and its kinetic energy, from its solid shape's mass and
/// inertia (`MassProperties::of`).
fn motion_of(w: &World, b: BodyId) -> (DVec3, DVec3, f64) {
    let mass = crate::MassProperties::of(&w.shape(b).unwrap(), &w.material(b).unwrap());
    let (m, [ix, iy, iz]) = (mass.mass.value(), mass.inertia.map(kn_units::KilogramMetersSquared::value));
    let (pose, (v, om)) = (w.pose(b).unwrap(), w.velocity(b).unwrap());
    let local = pose.rotation.inverse() * om;
    let l_local = DVec3::new(ix * local.x, iy * local.y, iz * local.z);
    let l = pose.rotation * l_local + pose.position.cross(v * m);
    (v * m, l, 0.5 * m * v.length_squared() + 0.5 * local.dot(l_local))
}

/// The rod and its tonne on a ball, moving at 1 m/s across the rod and turning at 0.3 rad/s about it, and a 0.4 m
/// steel cube (502 kg) at rest beside the rod's top, in no gravity, are joined there by a hinge: an inelastic impact
/// through the joint. Their momentum and angular momentum about the origin are kept to 1e-9 of their size and their
/// energy is not raised, at the join and over the next two steps; the momenta's solve is refined to convergence, not
/// three solves (the review's 4 % to 81 % left for such a subtree).
#[test]
fn joining_a_slender_subtree_keeps_its_momentum_and_raises_no_energy() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let moving = |shape: Shape, at: DVec3, spin: DVec3| {
        let mut d = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at));
        d.velocity = DVec3::X;
        d.angular_velocity = spin;
        d
    };
    let rod =
        w.add_body(&moving(Shape::cuboid(DVec3::new(0.005, 1.0, 0.005)), DVec3::Y * 0.5, DVec3::Y * 0.3)).unwrap();
    let r = f64::cbrt(1000.0 / (Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI));
    let load = w.add_body(&moving(Shape::Sphere { radius: Meters::new(r) }, DVec3::Y * -r, DVec3::ZERO)).unwrap();
    let foot = joint_here(&w, JointKind::Ball, rod, load, DVec3::ZERO, DVec3::Y);
    w.add_joint(rod, load, &foot).unwrap();
    let cube = w
        .add_body(&BodyDesc::dynamic(
            Shape::cuboid(DVec3::splat(0.4)),
            Material::STEEL,
            Pose::at(DVec3::new(0.0, 1.2, 0.0)),
        ))
        .unwrap();
    let total = |w: &World| {
        [rod, load, cube]
            .iter()
            .map(|&b| motion_of(w, b))
            .fold((DVec3::ZERO, DVec3::ZERO, 0.0), |a, b| (a.0 + b.0, a.1 + b.1, a.2 + b.2))
    };
    let (p0, l0, e0) = total(&w);
    let hinge = joint_here(&w, JointKind::Hinge { limits: None }, cube, rod, DVec3::Y, DVec3::Z);
    w.add_joint(cube, rod, &hinge).unwrap();
    for when in ["joined", "step 0", "step 1"] {
        let (p, l, e) = total(&w);
        assert!((p - p0).length() <= 1e-9 * p0.length(), "{when}: momentum {p} for {p0}");
        assert!((l - l0).length() <= 1e-9 * l0.length(), "{when}: angular momentum {l} for {l0}");
        assert!(e <= e0 * (1.0 + 1e-12), "{when}: energy {e} J from {e0} J");
        w.step();
    }
}

/// A 5 mm steel capsule 0.5 m long (0.31 kg) closes a loop: ball-jointed at one end to the world and at the other to
/// a 0.2 m steel block (62.8 kg) that swings from the world on a hinge, at 60 Hz in four substeps. The rod spins at
/// 50 rad/s about its own axis and the block swings at 3 rad/s. The balls carry no moment about the rod's axis and
/// gravity acts at its centre, on the axis, and its two moments across the axis are the same, so its spin about the
/// axis is cyclic (`I₃ ω̇₃ = (I₁ − I₂) ω₁ ω₂ = 0`; Goldstein, *Classical Mechanics*, 3rd ed., section 5.6) and must
/// stay at 50 rad/s, within 1e-9 of it, at every step (#43: fuzz seed 100084's loop rod reached 9,000 rad/s).
#[test]
fn a_round_rod_closing_a_loop_keeps_its_own_spin() {
    let mut w = World::new(Settings::default());
    let base =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y * 3.0)));
    let base = base.unwrap();
    let mut block =
        BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::new(0.5, 1.5, 0.0)));
    block.velocity = DVec3::X * 1.5;
    block.angular_velocity = DVec3::Z * 3.0;
    let block = w.add_body(&block).unwrap();
    let hinge = joint_here(&w, JointKind::Hinge { limits: None }, base, block, DVec3::new(0.5, 2.0, 0.0), DVec3::Z);
    w.add_joint(base, block, &hinge).unwrap();
    let shape = Shape::Capsule { half_length: Meters::new(0.245), radius: Meters::new(0.005) };
    let mut rod = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.25, 1.5, 0.0)));
    rod.velocity = DVec3::X * 0.75;
    rod.angular_velocity = DVec3::new(50.0, 0.0, 3.0);
    let rod = w.add_body(&rod).unwrap();
    let foot = joint_here(&w, JointKind::Ball, base, rod, DVec3::Y * 1.5, DVec3::X);
    w.add_joint(base, rod, &foot).unwrap();
    let eye = joint_here(&w, JointKind::Ball, rod, block, DVec3::new(0.5, 1.5, 0.0), DVec3::X);
    w.add_joint(rod, block, &eye).unwrap();
    for step in 0..240 {
        w.step();
        let axis = w.pose(rod).unwrap().rotation * DVec3::X;
        let spin = w.velocity(rod).unwrap().1.dot(axis);
        assert!((spin - 50.0).abs() <= 50.0 * 1e-9, "step {step}: the rod turns at {spin} rad/s about its own axis");
    }
}
