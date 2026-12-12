//! A contact's two friction rows solved together on the Coulomb disk (the round 12 review, finding 4).

use kn_math::{DQuat, DVec3};
use kn_units::Meters;

use super::{ground, joint_here};
use crate::{BodyDesc, JointKind, JointMotion, Material, Pose, Shape, World};

/// A 0.2 m steel wheel (0.1 m thick, 98.6 kg) spinning at 20 rad/s on a light aluminium arm hinged about a level
/// axis to a post, the arm holding the wheel's rim on the ground: a brake, the whole rig turned `yaw` about the
/// vertical. Unturned, its contact's first friction direction (−z) is one the hinges forbid, its second (−x) the
/// wheel's spin. Returns the world and the wheel's hinge.
fn braked_wheel(yaw: f64) -> (World, crate::JointId) {
    let mut w = World::default();
    ground(&mut w);
    let q = DQuat::from_rotation_y(yaw);
    let r = 0.2;
    // The arm from a pivot 0.6 m up, 1 m behind, down to the hub: nothing but the rim reaches the ground.
    let (pivot, hub) = (DVec3::new(-1.0, 0.6, 0.15), DVec3::new(0.0, r, 0.15));
    let post = Pose::new(q * pivot, q);
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, post)).unwrap();
    let arm_shape = Shape::cuboid(DVec3::new((hub - pivot).length(), 0.04, 0.04));
    let lean = DQuat::from_rotation_arc(DVec3::X, (hub - pivot).normalize());
    let arm_at = Pose::new(q * ((pivot + hub) * 0.5), q * lean);
    let arm = w.add_body(&BodyDesc::dynamic(arm_shape, Material::ALUMINIUM, arm_at)).unwrap();
    let j = joint_here(&w, JointKind::Hinge { limits: None }, post, arm, q * pivot, q * DVec3::Z);
    w.add_joint(post, arm, &j).unwrap();
    let shape = Shape::Cylinder { half_length: Meters::new(0.05), radius: Meters::new(r) };
    let turn = q * DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
    // 0.05 mm into the ground: a cylinder placed exactly touching finds no contact in its first step (`rolling.rs`).
    let mut d = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(q * DVec3::new(0.0, r - 5e-5, 0.0), turn));
    d.angular_velocity = q * DVec3::Z * 20.0;
    let wheel = w.add_body(&d).unwrap();
    let j = joint_here(&w, JointKind::Hinge { limits: None }, arm, wheel, q * hub, q * DVec3::Z);
    let hinge = w.add_joint(arm, wheel, &j).unwrap();
    w.ignore_contacts(arm, wheel);
    (w, hinge)
}

/// The brake works the same turned about the vertical: Coulomb friction is isotropic, so the rig turned 0.5 rad
/// stops its wheel exactly as the unturned one does. Over a quarter second from first contact, the two hinges' angles
/// agree to 1e-5 rad (measured 6.4e-7, the narrow phase's own difference at first contact) and their rates to 1 % of
/// what the stop leaves (1.7e-6 rad/s; measured 0.08 %, 1.4e-9 rad/s, since round 14's round slip, 1.4e-11 before),
/// and the brake takes the rate from 20 rad/s to under 1. Unturned, the contact's first
/// friction direction is one the hinges block: paired with a row of no mass, the old update froze both at their warm
/// start in every biased pass (none at first contact), and updated with the smaller mass it under-relaxed the turned
/// rig's free direction; the two rigs' angles stood 5.6e-3 rad apart (the round 12 review, finding 4).
#[test]
fn a_braked_wheel_stops_the_same_whichever_way_it_faces() {
    let run = |yaw: f64| {
        let (mut w, hinge) = braked_wheel(yaw);
        for _ in 0..64 {
            w.step();
        }
        assert_eq!(w.faults(), 0);
        match w.joint_motion(hinge) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            _ => panic!("not a hinge"),
        }
    };
    let (a, b) = (run(0.0), run(0.5));
    assert!((a.0 - b.0).abs() < 1e-5 && (a.1 - b.1).abs() < 1e-2 * a.1.abs(), "unturned {a:?}, turned {b:?}");
    assert!(a.1.abs() < 1.0, "the brake left the wheel at {} rad/s", a.1);
}

/// A 0.3 m steel cylinder lying on its curved side with its axis along the fall line of a 20° slope of friction 0.6,
/// welded to a small block that does not touch the slope (so a general tree, which holds forces through its free
/// motion, not a lone body), with an idling rotor whose drive keeps it awake, settled for a second: it then holds
/// within 1 mm over 10 s (measured: 9 µm). A round side's friction read the velocity alone, without the free motion's
/// drift that a flat side's anchor cancels, and it crept 47 mm in 10 s (the round 12 review, risk 6).
#[test]
fn a_round_side_on_a_slope_holds() {
    let mut w = World::default();
    let tilt = DQuat::from_rotation_z(20_f64.to_radians());
    let grip = Material { friction: 0.6, ..Material::STEEL };
    let slab = Pose { position: DVec3::ZERO, rotation: tilt };
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(10.0, 1.0, 10.0)), grip, slab)).unwrap();
    let r = 0.3;
    // Its axis (local x) along the slope, lying 0.05 mm into it.
    let start = tilt * DVec3::new(0.0, 0.5 + r - 5e-5, 0.0);
    let shape = Shape::Cylinder { half_length: Meters::new(0.4), radius: Meters::new(r) };
    let body = w.add_body(&BodyDesc::dynamic(shape, grip, Pose::new(start, tilt))).unwrap();
    let on_top = Pose::new(start + tilt * DVec3::new(0.0, r + 0.1, 0.0), tilt);
    let block = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.2)), grip, on_top)).unwrap();
    let weld = joint_here(&w, JointKind::Fixed, body, block, start + tilt * DVec3::new(0.0, r, 0.0), tilt * DVec3::X);
    w.add_joint(body, block, &weld).unwrap();
    // An idling engine's rotor on the block, driven, keeps the machine awake as a running engine does.
    let rotor_at = Pose::new(start + tilt * DVec3::new(0.0, r + 0.25, 0.0), tilt);
    let rotor = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), grip, rotor_at)).unwrap();
    let axle = joint_here(&w, JointKind::Hinge { limits: None }, block, rotor, rotor_at.position, tilt * DVec3::Y);
    let axle = w.add_joint(block, rotor, &axle).unwrap();
    let idle = crate::Drive::Torque {
        torque: kn_units::NewtonMeters::new(0.0),
        damping: kn_units::NewtonMeterSecondsPerRadian::new(1e-3),
    };
    w.set_joint_drive(axle, idle);
    // Settled for a second (its first steps slide it about 2 mm: three contact points on one body, solved by one
    // biased sweep, take some steps to share the load; recorded in decisions §29), then held for ten.
    for _ in 0..240 {
        w.step();
    }
    let settled = w.pose(body).unwrap().position;
    for _ in 0..2400 {
        w.step();
    }
    assert!(!w.is_asleep(body), "the engine did not keep it awake");
    let crept = (w.pose(body).unwrap().position - settled).length();
    assert!(crept < 1e-3, "it crept {crept} m in 10 s");
    assert_eq!(w.faults(), 0);
}

/// A lone 0.5 m steel box sliding at 4 m/s on level steel ground along the diagonal of its contact's friction axes
/// (`tangents` of +y: −z and −x) slows at `μ g`, friction being a force of at most `μ N` in any direction. The packed
/// solver clamps each axis to `μ N` alone, and on the diagonal the box slows at `√2 μ g` (#79). Its speed after
/// 0.25 s within 1 % of `v₀ − μ g t`.
///
/// Fails today: 8.37 m/s² against 5.88. The disk (each row in turn, the pair scaled back onto it) passes it, but a lone
/// box on a 20° slope at 74 % of its friction then settled 1.26 mm before sleeping, against 0.29 with the clamps (and
/// the slope test's 1 mm): the sequential corner solve leaves one corner exactly at its own `μ N`. A manifold's friction
/// solved as one patch is the fix; recorded in decisions §29.
#[test]
#[ignore = "#79: the packed solver's friction is clamped per axis"]
fn a_box_sliding_on_a_diagonal_slows_at_mu_g() {
    let mut w = World::default();
    let ground = Shape::cuboid(DVec3::new(100.0, 1.0, 100.0));
    w.add_body(&BodyDesc::fixed(ground, Material::STEEL, Pose::at(DVec3::Y * -0.5))).unwrap();
    let mut d = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.5)), Material::STEEL, Pose::at(DVec3::Y * 0.2499));
    let along = DVec3::new(1.0, 0.0, 1.0).normalize();
    d.velocity = along * 4.0;
    let boxed = w.add_body(&d).unwrap();
    // Settled on its face for a few steps before the slide is timed.
    for _ in 0..12 {
        w.step();
    }
    let (v0, h) = (w.velocity(boxed).unwrap().0.dot(along), w.settings().step.value());
    for _ in 0..60 {
        w.step();
    }
    let v = w.velocity(boxed).unwrap().0.dot(along);
    let mu = Material::STEEL.friction;
    let expected = v0 - mu * w.settings().g().value() * 60.0 * h;
    assert!((v / expected - 1.0).abs() < 0.01, "slid from {v0} to {v} m/s, expected {expected}");
}

/// A 0.1 m steel ball with a 50 mm steel block welded on top (a composite on the general solver, which holds forces
/// through its free motion), spinning at 30 rad/s about the vertical, pressed by 200 N through its centre onto a free
/// steel slab, in no gravity, for a quarter second: its contact is on its spin axis, so it does not slip. The same
/// with ball, block and slab all moving at 3 m/s along x must do the same, to 1e-9 m (Galilean invariance; round 13
/// review, finding 7): the round slip's start velocity, shifted to where the centre had moved, read `ω × h U` of a
/// common motion `U` as slip, 0.19 m/s of target at 240 Hz.
#[test]
fn a_round_contact_slips_the_same_in_a_moving_frame() {
    let run = |u: f64| {
        let mut w = World::new(crate::Settings { gravity: DVec3::ZERO, ..crate::Settings::default() });
        let r = 0.1;
        let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::new(1.0, 0.1, 1.0)), Material::STEEL, Pose::IDENTITY);
        desc.velocity = DVec3::X * u;
        let slab = w.add_body(&desc).unwrap();
        let centre = DVec3::Y * (0.05 + r - 1e-4);
        let mut desc = BodyDesc::dynamic(Shape::Sphere { radius: Meters::new(r) }, Material::STEEL, Pose::at(centre));
        desc.velocity = DVec3::X * u;
        desc.angular_velocity = DVec3::Y * 30.0;
        let ball = w.add_body(&desc).unwrap();
        desc.shape = Shape::cuboid(DVec3::splat(0.05));
        desc.pose = Pose::at(centre + DVec3::Y * (r + 0.025));
        let block = w.add_body(&desc).unwrap();
        let weld = joint_here(&w, JointKind::Fixed, ball, block, centre + DVec3::Y * r, DVec3::X);
        w.add_joint(ball, block, &weld).unwrap();
        for _ in 0..60 {
            w.apply_force(ball, DVec3::Y * -200.0, w.pose(ball).unwrap().position);
            w.step();
        }
        let across = w.pose(ball).unwrap().position - w.pose(slab).unwrap().position;
        (across.x, across.z)
    };
    let (still, moving) = (run(0.0), run(3.0));
    assert!(still.1.abs() < 1e-9 && still.0.abs() < 1e-9, "at rest the ball slid {still:?} m");
    assert!(
        (moving.0 - still.0).abs() < 1e-9 && (moving.1 - still.1).abs() < 1e-9,
        "moving, the ball slid {moving:?} m against {still:?} at rest"
    );
}

/// A 0.1 m steel ball slid across steel ground at 2 m/s until its friction holds a kept impulse, then grafted at its
/// pose onto a vertical slider from a post and held up by exactly its weight (round 13 review, finding 8). Its
/// contact with the ground stays, unloaded, and both its friction directions are now ones the slider forbids: rows of
/// no mass, skipped by the sweeps, kept their impulses at zero normal force, and the readout put them on the slider.
/// Every point keeps `|λ_t| ≤ μ λ_n` (to 1e-12 N·s), and the slider carries nothing sideways (under 1e-6 N).
#[test]
fn a_blocked_friction_row_keeps_no_impulse_past_its_normal() {
    let mut w = World::default();
    ground(&mut w);
    let r = 0.1;
    let mut desc =
        BodyDesc::dynamic(Shape::Sphere { radius: Meters::new(r) }, Material::STEEL, Pose::at(DVec3::Y * (r - 1e-5)));
    desc.velocity = DVec3::X * 2.0;
    let ball = w.add_body(&desc).unwrap();
    for _ in 0..24 {
        w.step();
    }
    let kept = w.contacts.points().iter().map(|p| p.lambda_t[0].abs() + p.lambda_t[1].abs()).fold(0.0, f64::max);
    assert!(kept > 0.0, "no friction impulse kept while sliding");
    let at = w.pose(ball).unwrap().position;
    let post = Shape::cuboid(DVec3::splat(0.05));
    let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(at + DVec3::Y * 0.5))).unwrap();
    w.ignore_contacts(post, ball);
    let d = joint_here(&w, JointKind::Slider { limits: None }, post, ball, at, DVec3::Y);
    let slider = w.add_joint(post, ball, &d).unwrap();
    let weight = Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI * r.powi(3) * 9.806_65;
    for _ in 0..12 {
        w.apply_force(ball, DVec3::Y * weight, w.pose(ball).unwrap().position);
        w.step();
    }
    let over = w
        .contacts
        .points()
        .iter()
        .map(|p| p.lambda_t[0].hypot(p.lambda_t[1]) - p.friction * p.lambda_n.max(0.0))
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(over < 1e-12, "a point's friction impulse is {over} N·s past its normal's limit");
    let load = w.joint_load(slider).unwrap();
    let sideways = load.force.y.hypot(load.force.z);
    assert!(sideways < 1e-6, "the slider carries {sideways} N sideways");
}
