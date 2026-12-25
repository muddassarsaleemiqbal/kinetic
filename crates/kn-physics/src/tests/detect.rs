//! Contacts found once every few steps (`Settings::detect_steps`), with a speculative margin for the span's motion,
//! and sooner when a body leaves the bounds that margin gave it.

use kn_math::DVec3;
use kn_units::{Meters, Newtons};

use crate::{BodyDesc, Material, Pose, Settings, Shape, World};

/// A 0.1 m steel ball at rest 0.1 m in front of a fixed steel plate 5 mm thick, in no gravity, pushed toward it in the
/// second step of a four-step span to 20 m/s (8.3 cm a step: it cannot pass the plate in the step it is pushed). Its
/// contacts were found at rest, so the span's margin did not reach the plate; by the next scheduled search it would be
/// 0.25 m on, through the plate. It leaves its bounds after the push, its contacts are found again before the next
/// step is solved, and it stops on the plate's near face, as it does with contacts found every step.
#[test]
fn a_body_sped_up_between_detections_does_not_tunnel() {
    for every in [4, 1] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, detect_steps: every, ..Settings::default() });
        let plate = Shape::cuboid(DVec3::new(0.005, 1.0, 1.0));
        w.add_body(&BodyDesc::fixed(plate, Material::STEEL, Pose::at(DVec3::X * 0.2025))).unwrap();
        let ball = Shape::Sphere { radius: Meters::new(0.05) };
        let ball = w.add_body(&BodyDesc::dynamic(ball, Material::STEEL, Pose::at(DVec3::X * 0.05))).unwrap();
        w.step();
        let mass = Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI * 0.05_f64.powi(3);
        let h = w.settings().step.value();
        w.apply_force(ball, DVec3::X * (mass * 20.0 / h), w.pose(ball).unwrap().position);
        for _ in 0..40 {
            w.step();
        }
        let x = w.pose(ball).unwrap().position.x;
        assert!(x < 0.2 - 0.05 + 1e-3, "every {every}: the ball's centre is at {x} m, the plate's face at 0.2");
        assert_eq!(w.faults(), 0);
    }
}

/// Two 5 mm steel balls 40 mm apart along x, both moving at +12 m/s in no gravity (round 13 review, finding 1). Found
/// together, they close at nothing, so no point is found across their 30 mm gap, which is past the search's 22 mm
/// reach. In the second step the leader is braked to rest (`−12 m / h`): it moves 25 mm against its follower's 50,
/// both well inside the 200 mm their four-step bounds allow, and the gap is 5 mm. The follower must stop on it, as
/// it does with contacts found every step: never more than 1 mm into it, never past it.
#[test]
fn a_body_braked_between_detections_is_not_passed_by_its_follower() {
    for every in [4, 1] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, detect_steps: every, ..Settings::default() });
        let r = 0.005;
        let ball = Shape::Sphere { radius: Meters::new(r) };
        let mut desc = BodyDesc::dynamic(ball, Material::STEEL, Pose::at(DVec3::ZERO));
        desc.velocity = DVec3::X * 12.0;
        let rear = w.add_body(&desc).unwrap();
        desc.pose = Pose::at(DVec3::X * 0.04);
        let front = w.add_body(&desc).unwrap();
        w.step();
        let mass = Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI * r.powi(3);
        let h = w.settings().step.value();
        w.apply_force(front, DVec3::X * (-12.0 * mass / h), w.pose(front).unwrap().position);
        let mut closest = f64::INFINITY;
        for _ in 0..20 {
            w.step();
            let gap = w.pose(front).unwrap().position.x - w.pose(rear).unwrap().position.x - 2.0 * r;
            closest = closest.min(gap);
        }
        assert!(closest > -1e-3, "every {every}: the follower went {} mm into or past the leader", -closest * 1e3);
    }
}

/// The same two balls, the leader instead given a force that changes its velocity by −26 m/s over the second step
/// (the round 14 review, finding 1): over that step the follower moves 50 mm, the leader `12 h − 26 h / 2`, 4.2 mm
/// back, so they would cross inside the step, each still within its bounds and the leader's path read from the step's
/// start. A force applied for the coming step is counted by the path check and by the search's reach, as the
/// velocity change it gives: the leader is found again with its follower before the step, and stops it, contacts
/// found every step or every fourth: the follower never more than 1 mm into it, never past it.
#[test]
fn a_body_pushed_back_within_a_step_is_not_passed_by_its_follower() {
    for every in [4, 1] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, detect_steps: every, ..Settings::default() });
        let r = 0.005;
        let ball = Shape::Sphere { radius: Meters::new(r) };
        let mut desc = BodyDesc::dynamic(ball, Material::STEEL, Pose::at(DVec3::ZERO));
        desc.velocity = DVec3::X * 12.0;
        let rear = w.add_body(&desc).unwrap();
        desc.pose = Pose::at(DVec3::X * 0.04);
        let front = w.add_body(&desc).unwrap();
        w.step();
        let mass = Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI * r.powi(3);
        let h = w.settings().step.value();
        w.apply_force(front, DVec3::X * (-26.0 * mass / h), w.pose(front).unwrap().position);
        let mut closest = f64::INFINITY;
        for _ in 0..20 {
            w.step();
            let gap = w.pose(front).unwrap().position.x - w.pose(rear).unwrap().position.x - 2.0 * r;
            closest = closest.min(gap);
        }
        assert!(closest > -1e-3, "every {every}: the follower went {} mm into or past the leader", -closest * 1e3);
    }
}

/// The same two balls, the leader on a slider along x from a fixed post far to its side, its drive set for the second
/// step alone to a force that changes its velocity by −26 m/s over it (#83: a drive changes a link's velocity within
/// a step as an applied force does). The drive is counted by the path check and the search's reach, from the joint's
/// articulated inertia: the follower never more than 1 mm into the leader, never past it, contacts found every step
/// or every fourth.
#[test]
fn a_body_driven_back_within_a_step_is_not_passed_by_its_follower() {
    for every in [4, 1] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, detect_steps: every, ..Settings::default() });
        let r = 0.005;
        let ball = Shape::Sphere { radius: Meters::new(r) };
        let post = Shape::cuboid(DVec3::splat(0.05));
        let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::new(0.04, 0.5, 0.0)))).unwrap();
        let mut desc = BodyDesc::dynamic(ball, Material::STEEL, Pose::at(DVec3::ZERO));
        desc.velocity = DVec3::X * 12.0;
        let rear = w.add_body(&desc).unwrap();
        desc.pose = Pose::at(DVec3::X * 0.04);
        let front = w.add_body(&desc).unwrap();
        let d =
            super::joint_here(&w, crate::JointKind::Slider { limits: None }, post, front, DVec3::X * 0.04, DVec3::X);
        let slider = w.add_joint(post, front, &d).unwrap();
        w.step();
        let mass = Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI * r.powi(3);
        let h = w.settings().step.value();
        let drive = |force: f64| crate::Drive::Force { force: Newtons::new(force), damping: Default::default() };
        w.set_joint_drive(slider, drive(-26.0 * mass / h));
        w.step();
        w.set_joint_drive(slider, drive(0.0));
        let mut closest = f64::INFINITY;
        for _ in 0..20 {
            let gap = w.pose(front).unwrap().position.x - w.pose(rear).unwrap().position.x - 2.0 * r;
            closest = closest.min(gap);
            w.step();
        }
        assert!(closest > -1e-3, "every {every}: the follower went {} mm into or past the leader", -closest * 1e3);
    }
}

/// A 5 mm steel ball on a slider along x from a fixed post (so the general solver steps it), at rest 60 mm short of a
/// fixed 5 mm plate, in no gravity, contacts found every fourth step (round 13 review, finding 4). After the first
/// step it is pushed to 20 m/s; after the second the world is cloned. The clone's packed solver is made afresh, its
/// list of the general solver's trees empty until it plans, and the escape check that reads that list saw nothing:
/// the clone went 83 mm on without a contact. Stepped on side by side, the clone and the original agree bit for
/// bit, and the ball stops at the plate's face in both.
#[test]
fn a_clone_mid_span_finds_what_the_original_finds() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, detect_steps: 4, ..Settings::default() });
    let r = 0.005;
    let post = Shape::cuboid(DVec3::splat(0.05));
    let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::new(0.0, 0.5, 0.0)))).unwrap();
    let plate = Shape::cuboid(DVec3::new(0.005, 0.2, 0.2));
    w.add_body(&BodyDesc::fixed(plate, Material::STEEL, Pose::at(DVec3::X * (r + 0.06 + 0.0025)))).unwrap();
    let ball = Shape::Sphere { radius: Meters::new(r) };
    let ball = w.add_body(&BodyDesc::dynamic(ball, Material::STEEL, Pose::at(DVec3::ZERO))).unwrap();
    let d = super::joint_here(&w, crate::JointKind::Slider { limits: None }, post, ball, DVec3::ZERO, DVec3::X);
    w.add_joint(post, ball, &d).unwrap();
    w.step();
    let mass = Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI * r.powi(3);
    let h = w.settings().step.value();
    w.apply_force(ball, DVec3::X * (mass * 20.0 / h), w.pose(ball).unwrap().position);
    w.step();
    let mut copy = w.clone();
    for _ in 0..20 {
        w.step();
        copy.step();
        let (a, b) = (w.pose(ball).unwrap().position, copy.pose(ball).unwrap().position);
        assert_eq!(a.to_array().map(f64::to_bits), b.to_array().map(f64::to_bits), "original {a}, clone {b}");
    }
    let x = copy.pose(ball).unwrap().position.x;
    assert!(x < 0.06 + 1e-3, "the ball's surface is {} mm past the plate's face", (x - 0.06) * 1e3);
}

/// The round 15 review's finding 3: a 5 mm steel ball (4.1 g) at rest 50 mm from a fixed one, no gravity, given a
/// force toward it worth 3 m/s over a 240 Hz step, and then a tenth of its mass (785 kg/m³, a wooden ball's) before
/// the step: 30 m/s, 125 mm a step. The force's reach was found when it was applied, from the mass then, and the
/// search did not reach across the 40 mm gap: the ball went through. Force then mass and mass then force must both
/// stop it at the fixed ball's face, and move it alike.
#[test]
fn a_force_reaches_as_far_as_the_mass_the_step_uses() {
    let r = 0.005;
    let ball = Shape::Sphere { radius: Meters::new(r) };
    let steel = crate::MassProperties::of(&ball, &Material::STEEL);
    let m0 = steel.mass.value();
    let light = crate::MassProperties {
        mass: kn_units::Kilograms::new(0.1 * m0),
        inertia: steel.inertia.map(|i| kn_units::KilogramMetersSquared::new(0.1 * i.value())),
        volume: steel.volume,
    };
    let mut ends = Vec::new();
    for force_first in [true, false] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        w.add_body(&BodyDesc::fixed(ball, Material::STEEL, Pose::at(DVec3::X * 0.05))).unwrap();
        let moving = w.add_body(&BodyDesc::dynamic(ball, Material::STEEL, Pose::at(DVec3::ZERO))).unwrap();
        w.step();
        let force = DVec3::X * (m0 * 3.0 / w.settings().step.value());
        if force_first {
            w.apply_force(moving, force, DVec3::ZERO);
            assert!(w.set_mass(moving, light));
        } else {
            assert!(w.set_mass(moving, light));
            w.apply_force(moving, force, DVec3::ZERO);
        }
        let mut furthest = f64::NEG_INFINITY;
        for _ in 0..4 {
            w.step();
            furthest = furthest.max(w.pose(moving).unwrap().position.x);
        }
        assert!(furthest < 0.05 - 2.0 * r + 1e-3, "force first {force_first}: the ball went to x = {furthest} m");
        ends.push((w.pose(moving).unwrap().position, w.velocity(moving).unwrap().0));
    }
    assert_eq!(ends.first(), ends.last(), "force then mass and mass then force differ");
}

/// A steel wheel placed exactly touching the ground on its rim, its centre at its radius, at three sizes: its first
/// step finds the ground and it rests, sinking less than a 0.7 m box placed exactly touching beside it (measured
/// 3.1e-6 to 3.8e-6 m against the box's 4.9e-6: the contact's own softness under the weight). It once fell freely
/// for that step, `½ g h²`, 8.5e-5 m at 240 Hz (#68).
#[test]
fn a_cylinder_placed_exactly_touching_rests_from_its_first_step() {
    for (r, half) in [(0.35, 0.1), (0.05, 0.02), (1.2, 0.3)] {
        let mut w = World::default();
        super::ground(&mut w);
        let shape = Shape::Cylinder { half_length: Meters::new(half), radius: Meters::new(r) };
        let turn = kn_math::DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
        let wheel = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(DVec3::Y * r, turn))).unwrap();
        let cube = Shape::cuboid(DVec3::splat(0.7));
        let cube = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(5.0, 0.35, 0.0)))).unwrap();
        w.step();
        let sank = r - w.pose(wheel).unwrap().position.y;
        let box_sank = 0.35 - w.pose(cube).unwrap().position.y;
        assert!(sank < box_sank, "the {r} m wheel sank {sank} m in its first step (the box {box_sank} m)");
        assert_eq!(w.faults(), 0);
    }
}

/// A light steel arm, 1 m long, floats free in no gravity with a heavy flywheel (222 kg) hinged on it at its middle
/// about z; two 5 mm fixed balls stand 30 mm either side of the arm near its tip. For one step the hinge's drive turns
/// the flywheel with 2,500 N·m: the flywheel speeds up by 1 rad/s, and the arm, its drive's reaction, by 40 rad/s the
/// other way, its tip by 20 m/s, 83 mm in that step. The drive's reaction on the rest of its tree is counted by the
/// path check and the search's reach from the tree's articulated inertias (#102; Featherstone 2008, §7.3), so the arm
/// stops on a ball, never more than 1 mm into it and never past it, contacts found every step or every fourth, or beside
/// the network whose drive it is, before that is known ([`World::step_coupled`]).
/// Counted on the driven link and its outboard links alone (#83), the arm's reach stayed its rest's and it swept 15
/// mm into the ball within the step.
#[test]
fn a_drives_reaction_on_the_rest_of_its_tree_is_not_passed_through() {
    for (every, coupled) in [(4, false), (1, false), (1, true)] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, detect_steps: every, ..Settings::default() });
        let (half, r) = (DVec3::new(0.5, 0.01, 0.01), 0.005);
        let arm = w.add_body(&BodyDesc::dynamic(Shape::cuboid(half * 2.0), Material::STEEL, Pose::IDENTITY)).unwrap();
        let disc = Shape::Cylinder { half_length: Meters::new(0.05), radius: Meters::new(0.3) };
        let across = kn_math::DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
        let wheel = w.add_body(&BodyDesc::dynamic(disc, Material::STEEL, Pose::new(DVec3::Z * 0.2, across))).unwrap();
        let ball = Shape::Sphere { radius: Meters::new(r) };
        let balls = [DVec3::new(0.49, 0.045, 0.0), DVec3::new(0.49, -0.045, 0.0)];
        for at in balls {
            w.add_body(&BodyDesc::fixed(ball, Material::STEEL, Pose::at(at))).unwrap();
        }
        let d = super::joint_here(&w, crate::JointKind::Hinge { limits: None }, arm, wheel, DVec3::Z * 0.1, DVec3::Z);
        let hinge = w.add_joint(arm, wheel, &d).unwrap();
        w.step();
        let torque = |t: f64| crate::Drive::Torque {
            torque: kn_units::NewtonMeters::new(t),
            damping: kn_units::NewtonMeterSecondsPerRadian::new(0.0),
        };
        let mut deepest = f64::INFINITY;
        for k in 0..20 {
            let drive = torque(if k == 0 { 2500.0 } else { 0.0 });
            if coupled {
                let set = |w: &mut World, (): &mut ()| {
                    w.set_joint_drive(hinge, drive);
                };
                w.step_coupled(w.drive_awake(hinge), None, || (), set, |_, ()| (), |()| ());
            } else {
                w.set_joint_drive(hinge, drive);
                w.step();
            }
            let pose = w.pose(arm).unwrap();
            for at in balls {
                // The ball's centre in the arm's axes: beside the arm, its gap to the arm's face, signed by the side
                // it started on.
                let local = pose.inverse().transform_point(at);
                if local.x.abs() <= half.x {
                    deepest = deepest.min(local.y * at.y.signum() - half.y - r);
                }
            }
        }
        let how = if coupled { "coupled" } else { "alone" };
        assert!(deepest > -1e-3, "every {every}, {how}: the arm went {} mm into or past a ball", -deepest * 1e3);
    }
}

/// An aluminium box rod 0.78 m long and 50 mm square, hinged at one end about z on a fixed anchor, is spun by one
/// step of its drive to 40 rad/s toward a fixed steel plate, 19 mm thick and 0.7 m long, laid along the line from
/// the hinge at 0.6 rad with its near end 0.3 m out. The rod's face, 25 mm from its axis, meets the plate's near
/// corner, at 0.300 m and −0.0317 rad from the plate's line, when `0.300 sin Δ = 0.025`: at Δ = 0.0834 rad, so with the
/// rod at 0.6 − 0.0317 − 0.0834 = 0.4850 rad. At 60 Hz × 4 the rod turns 0.67 rad a step, and with its contacts found
/// once a step it crossed the plate and went on round (#105); it must stop on the plate's face, within 5 mrad (1.5
/// mm at the corner) of that angle, as at 240 Hz.
#[test]
fn a_part_turning_fast_on_a_hinge_stops_on_a_thin_plate_at_a_long_step() {
    for (hz, substeps, half_second) in [(60.0, 4, 30), (240.0, 1, 120)] {
        let settings =
            Settings { gravity: DVec3::ZERO, step: kn_units::Seconds::new(1.0 / hz), substeps, ..Settings::default() };
        let mut w = World::new(settings);
        let anchor = Shape::Sphere { radius: Meters::new(0.01) };
        let anchor = w.add_body(&BodyDesc::fixed(anchor, Material::STEEL, Pose::IDENTITY)).unwrap();
        let (len, side, start) = (0.78, 0.05, -0.4_f64);
        let along = DVec3::new(start.cos(), start.sin(), 0.0);
        let turned = kn_math::DQuat::from_rotation_z(start);
        let rod = Shape::cuboid(DVec3::new(len, side, side));
        let rod =
            w.add_body(&BodyDesc::dynamic(rod, Material::ALUMINIUM, Pose::new(along * (len / 2.0), turned))).unwrap();
        w.ignore_contacts(anchor, rod);
        let line = 0.6_f64;
        let plate_at = Pose::new(DVec3::new(line.cos(), line.sin(), 0.0) * 0.65, kn_math::DQuat::from_rotation_z(line));
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(0.7, 0.019, 0.4)), Material::STEEL, plate_at)).unwrap();
        let d = super::joint_here(&w, crate::JointKind::Hinge { limits: None }, anchor, rod, DVec3::ZERO, DVec3::Z);
        let hinge = w.add_joint(anchor, rod, &d).unwrap();
        // The rod's moment about its end: `m (L²/3 + a²/12)` for a bar of side `a`.
        let mass = Material::ALUMINIUM.density.value() * len * side * side;
        let inertia = mass * (len * len / 3.0 + side * side / 12.0);
        let torque = |t: f64| crate::Drive::Torque {
            torque: kn_units::NewtonMeters::new(t),
            damping: kn_units::NewtonMeterSecondsPerRadian::new(0.0),
        };
        w.set_joint_drive(hinge, torque(inertia * 40.0 * hz));
        w.step();
        w.set_joint_drive(hinge, torque(0.0));
        let spin = w.velocity(rod).unwrap().1.z;
        assert!((spin - 40.0).abs() < 1e-6, "{hz} Hz: the rod was spun to {spin} rad/s");
        let mut most = f64::NEG_INFINITY;
        for _ in 0..half_second {
            w.step();
            let at = w.pose(rod).unwrap().position;
            most = most.max(at.y.atan2(at.x));
        }
        assert!(most < 0.4850 + 5e-3, "{hz} Hz: the rod turned to {most} rad, its face meeting the plate at 0.4850");
    }
}
