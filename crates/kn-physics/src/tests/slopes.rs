//! Boxes sliding and resting on slopes, and a strike on the ground: friction against Coulomb's law, energy kept.

use kn_math::DVec3;

use super::{ground, sixtieth};
use crate::*;

/// A 1 m wooden box sliding at 3 m/s on concrete stops after `v² / (2 μ g)` (Coulomb friction; Meriam & Kraige,
/// *Dynamics*, section 3/4), with `μ = √(0.4 × 0.6)` the materials' combined coefficient: 0.937 m. Tolerance 2 %
/// (the substep's lag in the first contact is `v h`, 1.3 %).
#[test]
fn a_sliding_box_stops_at_v_squared_over_two_mu_g() {
    let mut w = World::default();
    ground(&mut w);
    let mut desc =
        BodyDesc::dynamic(Shape::cuboid(DVec3::splat(1.0)), Material::WOOD, Pose::at(DVec3::new(0.0, 0.5, 0.0)));
    desc.velocity = DVec3::new(3.0, 0.0, 0.0);
    let body = w.add_body(&desc).unwrap();
    for _ in 0..90 {
        sixtieth(&mut w);
    }
    let mu = (Material::WOOD.friction * Material::CONCRETE.friction).sqrt();
    let expected = 9.0 / (2.0 * mu * 9.806_65);
    let x = w.pose(body).unwrap().position.x;
    assert!((x - expected).abs() < 0.02 * expected, "stopped at {x} m, expected {expected} m");
    assert!(w.velocity(body).unwrap().0.length() < 1e-3, "still moving");
}

/// A 1 m box on a 20° slope, both surfaces of friction 0.6, released at rest touching it, through the packed solver
/// alone (`welded` false) or, with a small block welded on top so that it is a tree of two links, through the general
/// solver, for 10 s: how far it slid along the slope and how far it moved along its normal (out of it positive).
fn creep_on_a_slope(welded: bool) -> (f64, f64) {
    let mut w = World::default();
    let tilt = kn_math::DQuat::from_rotation_z(20_f64.to_radians());
    let grip = Material { friction: 0.6, ..Material::WOOD };
    let slab = Pose { position: DVec3::ZERO, rotation: tilt };
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(10.0, 1.0, 10.0)), grip, slab)).unwrap();
    let start = tilt * DVec3::Y;
    let body = w
        .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(1.0)), grip, Pose { position: start, rotation: tilt }))
        .unwrap();
    if welded {
        let at = Pose { position: start + tilt * DVec3::new(0.0, 0.6, 0.0), rotation: tilt };
        let block = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.2)), grip, at)).unwrap();
        let weld = JointDesc::new(JointKind::Fixed, DVec3::new(0.0, 0.6, 0.0), DVec3::ZERO, DVec3::X);
        w.add_joint(body, block, &weld).unwrap();
    }
    for _ in 0..600 {
        sixtieth(&mut w);
    }
    let moved = w.pose(body).unwrap().position - start;
    let normal = tilt * DVec3::Y;
    ((moved - normal * moved.dot(normal)).length(), moved.dot(normal))
}

/// `tan 20° = 0.364 < 0.6`, so static friction holds the box (Coulomb; Meriam & Kraige, *Statics*, section 6/3): it
/// slides at most 1 mm along the slope in 10 s, whichever solver steps it (measured: 0.18 mm packed, 8 µm general),
/// where friction on the velocity alone let it creep by the exact integration's `½ g h² sin θ` a substep. Along its
/// normal it settles into the slab no deeper than the contact's own compliance allows: a soft contact is a spring
/// of natural frequency `ω` (`Settings::contact_hertz`, 30 Hz), whose static deflection under the normal part of gravity is
/// `g cos θ / ω²`, 0.259 mm (measured: 0.169 mm packed, 14 µm out general), and no more than that out of it. The two
/// were one 1 mm bound on the whole displacement, which read the settling as creep (#79, the parent's decision in
/// decisions §30).
#[test]
fn a_box_on_a_20_degree_slope_with_friction_0_6_stays_put_for_10_s() {
    let omega = core::f64::consts::TAU * 30.0;
    let deflection = 9.806_65 * 20_f64.to_radians().cos() / (omega * omega);
    for welded in [false, true] {
        let (along, normal) = creep_on_a_slope(welded);
        assert!(along < 1e-3, "welded {welded}: slid {along} m in 10 s");
        assert!(normal.abs() <= deflection, "welded {welded}: moved {normal} m along its normal");
    }
}

/// A 1 m wooden box on a concrete slab tilted 20° holds still: static friction holds while `tan θ` (0.364) is below
/// `μ` (0.49; Meriam & Kraige, *Statics*, section 6/3). Placed touching, in 2.5 s it may slide at most 1 mm along the
/// slope (measured 0.18 mm) and settle along its normal no more than the contact's static deflection (0.17 mm against
/// 0.259); friction on the velocity alone let it creep by the exact integration's `½ g h² sin θ` a substep. At 74 % of
/// its friction it crept 1.09 mm with the patch's friction exact (#79): one sweep of the relaxing pass left its face's
/// rocking mode at 9.4 mrad/s (`lone/solve.rs`, `SETTLED`).
#[test]
fn a_box_on_a_gentle_incline_holds_still() {
    let mut w = World::default();
    let tilt = kn_math::DQuat::from_rotation_z(20_f64.to_radians());
    let slab = Pose { position: DVec3::ZERO, rotation: tilt };
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(10.0, 1.0, 10.0)), Material::CONCRETE, slab)).unwrap();
    let start = tilt * DVec3::Y;
    let body = w
        .add_body(&BodyDesc::dynamic(
            Shape::cuboid(DVec3::splat(1.0)),
            Material::WOOD,
            Pose { position: start, rotation: tilt },
        ))
        .unwrap();
    for _ in 0..150 {
        sixtieth(&mut w);
    }
    let moved = w.pose(body).unwrap().position - start;
    let normal = tilt * DVec3::Y;
    let (along, out) = ((moved - normal * moved.dot(normal)).length(), moved.dot(normal));
    let omega = core::f64::consts::TAU * 30.0;
    let deflection = 9.806_65 * 20_f64.to_radians().cos() / (omega * omega);
    assert!(along < 1e-3, "slid {along} m in 2.5 s");
    assert!(out.abs() <= deflection, "moved {out} m along its normal");
}

/// Issue #60: a steel member (240 × 80 × 80 mm, 12.06 kg) knocked off scene G's collapse falls at 17 m/s spinning
/// at 103 rad/s and strikes the ground. A strike cannot add energy: its kinetic plus potential energy, 2,108 J
/// before, may only fall. Each contact row predicted its anchor's motion over the substep as `h J v` plus the free
/// motion's drift to first order in the rotation, which leaves out the anchor's swing round the centre,
/// `½ Δθ × (Δθ × r)`; spun up by the strike to 0.9 rad a substep, the rows pushed against motion the corners would
/// not make, spun the member up further and left it at 441 rad/s with 6.4 kJ. Taken whole, the strike leaves it at
/// most at its start energy (tolerance 1 J). At 12 or more substeps a step the old rows held too.
#[test]
fn a_spinning_member_striking_the_ground_gains_no_energy() {
    let mut w = World::default();
    ground(&mut w);
    let rot = kn_math::DQuat::from_xyzw(
        -0.555_049_402_814_801_3,
        -0.318_805_810_224_496_9,
        0.513_210_283_856_135_1,
        -0.571_750_138_037_884_4,
    );
    let size = DVec3::new(0.24, 0.08, 0.08);
    let mut desc = BodyDesc::dynamic(
        Shape::cuboid(size),
        Material::STEEL,
        Pose {
            position: DVec3::new(0.643_740_133_823_503, 0.611_681_423_761_308_9, -6.301_593_324_902_13),
            rotation: rot,
        },
    );
    desc.velocity = DVec3::new(2.440_549_956_538_762_3, -16.763_002_270_787_734, -0.896_648_059_973_528_3);
    desc.angular_velocity = DVec3::new(-49.656_992_006_072_54, 55.202_238_500_984_855, -71.890_844_599_109_95);
    let body = w.add_body(&desc).unwrap();
    let m = Material::STEEL.density.value() * size.x * size.y * size.z;
    let inertia = DVec3::new(
        m * (size.y * size.y + size.z * size.z) / 12.0,
        m * (size.x * size.x + size.z * size.z) / 12.0,
        m * (size.x * size.x + size.y * size.y) / 12.0,
    );
    let energy = |v: DVec3, w_body: DVec3, y: f64| {
        0.5 * m * v.length_squared() + 0.5 * (inertia * w_body * w_body).element_sum() + m * 9.806_65 * y
    };
    let before = energy(desc.velocity, rot.inverse() * desc.angular_velocity, desc.pose.position.y);
    let (mut most, mut change, mut lowest) = (before, 0.0_f64, f64::INFINITY);
    for _ in 0..15 {
        sixtieth(&mut w);
        let p = w.pose(body).unwrap();
        let (v, om) = w.velocity(body).unwrap();
        most = most.max(energy(v, p.rotation.inverse() * om, p.position.y));
        change = change.max((v - desc.velocity).length());
        lowest = lowest.min(p.position.y);
    }
    // It did strike (the review of round 8: the test passed whether or not it hit the ground) and did not pass through.
    assert!(change > 1.0 && lowest >= 0.0, "no strike: its velocity changed {change} m/s, lowest at {lowest} m");
    assert!(most <= before + 1.0, "{before:.1} J before the strike, {most:.1} J after");
}
