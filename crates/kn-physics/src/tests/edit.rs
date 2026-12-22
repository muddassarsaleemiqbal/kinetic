//! A body's mass given, a body removed, and the loads on a body read: what rigid groups of welded parts need
//! (issue #56).

use super::sixtieth;
use kn_math::DVec3;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms};

use super::{ground, joint_here};
use crate::{
    BodyDesc, BodyId, BodyLoad, ContactLayers, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind,
    MassProperties, Material, Payload, Pose, RowSide, Settings, Shape, World,
};

/// A body given its mass and inertia moves by them, not by its shape: pushed off-centre by `F` for one second in no
/// gravity, a 0.4 m cube given 500 kg and `I_z` 20 kg·m² reaches `v = F t / m` and `ω = r F t / I`
/// (Newton's second law, and Euler's for a principal axis).
#[test]
fn a_body_given_its_mass_moves_by_it() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let i = KilogramMetersSquared::new(20.0);
    let mass = MassProperties { mass: Kilograms::new(500.0), inertia: [i; 3], volume: CubicMeters::new(0.064) };
    let cube = Shape::cuboid(DVec3::splat(0.4));
    let b = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::IDENTITY).with_mass(mass)).unwrap();
    let (f, r) = (100.0, 0.4);
    // A force is applied for one step: every step of the second, at the default 240 Hz.
    for _ in 0..240 {
        let at = w.pose(b).unwrap().position;
        w.apply_force(b, DVec3::X * f, at + DVec3::Y * r);
        w.step();
    }
    let (v, om) = w.velocity(b).unwrap();
    assert!((v.x - f / 500.0).abs() < 1e-9, "v {v}");
    // The force turns with nothing: the moment is r F about −z while the body turns (it is a sphere in inertia).
    assert!((om.z + r * f / 20.0).abs() < 1e-6, "ω {om}");
}

/// A link taken out of a hanging chain drops what hung from it: the bob falls freely, `½ g t²` in half a second, and
/// the removed link is gone from the world.
#[test]
fn a_removed_link_lets_what_hung_from_it_fall() {
    let mut w = World::new(Settings::default());
    let post = w
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y * 10.0)))
        .unwrap();
    let rod = Shape::cuboid(DVec3::new(0.02, 0.25, 0.02));
    let link = w.add_body(&BodyDesc::dynamic(rod, Material::STEEL, Pose::at(DVec3::Y * 9.65))).unwrap();
    let bob = w
        .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y * 9.3)))
        .unwrap();
    let ball = |at: f64| JointDesc::new(JointKind::Ball, DVec3::Y * at, DVec3::Y * 0.25, DVec3::X);
    w.add_joint(post, link, &ball(-0.1)).unwrap();
    let mut hang = ball(-0.25);
    hang.anchor_child = DVec3::Y * 0.1;
    w.add_joint(link, bob, &hang).unwrap();
    for _ in 0..30 {
        sixtieth(&mut w);
    }
    let y0 = w.pose(bob).unwrap().position.y;
    assert!(w.remove_body(link));
    assert!(w.pose(link).is_none() && w.bodies().all(|b| b != link) && !w.remove_body(link));
    let steps = 30;
    for _ in 0..steps {
        sixtieth(&mut w);
    }
    let t = f64::from(steps) / 60.0;
    let fall = y0 - w.pose(bob).unwrap().position.y;
    let expected = 0.5 * Settings::default().gravity.length() * t * t;
    assert!((fall - expected).abs() < 0.01 * expected, "fell {fall} m against {expected}");
}

/// The loads read on a box resting on the ground add up to its weight, and a bob hanging still from a post is held
/// up by its joint's load, `m g`; read after half a second, before they sleep.
#[test]
fn the_loads_on_a_resting_body_add_up_to_its_weight() {
    let mut w = World::new(Settings::default());
    ground(&mut w);
    let cube = Shape::cuboid(DVec3::splat(0.25));
    let resting = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::Y * 0.25))).unwrap();
    let post = w
        .add_body(&BodyDesc::fixed(
            Shape::cuboid(DVec3::splat(0.1)),
            Material::STEEL,
            Pose::at(DVec3::new(5.0, 3.0, 0.0)),
        ))
        .unwrap();
    let bob = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(5.0, 2.5, 0.0)))).unwrap();
    w.add_joint(post, bob, &JointDesc::new(JointKind::Ball, DVec3::Y * -0.25, DVec3::Y * 0.25, DVec3::X)).unwrap();
    for _ in 0..30 {
        sixtieth(&mut w);
    }
    assert!(!w.is_asleep(resting) && !w.is_asleep(bob));
    let g = Settings::default().gravity.length();
    let mut loads: Vec<BodyLoad> = Vec::new();
    for body in [resting, bob] {
        w.body_loads(body, &mut loads);
        let weight = MassProperties::of(&cube, &Material::STEEL).mass.value() * g;
        let up: f64 = loads.iter().map(|l| l.force.y).sum();
        assert!((up - weight).abs() < 0.005 * weight, "{} loads hold {up} N against {weight} N", loads.len());
    }
}

/// Two blocks joined by a ball joint fall freely: the joint carries nothing.
#[test]
fn a_joint_between_two_falling_blocks_carries_nothing() {
    let mut w = World::new(Settings::default());
    let cube = Shape::cuboid(DVec3::splat(0.25));
    let a = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(0.0, 50.0, 0.0)))).unwrap();
    let b = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(0.6, 50.0, 0.0)))).unwrap();
    let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::X * 0.3, DVec3::X * -0.3, DVec3::Z);
    hinge.frame_parent = kn_math::DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    hinge.frame_child = hinge.frame_parent;
    let joint = w.add_joint(a, b, &hinge).unwrap();
    let weight = MassProperties::of(&cube, &Material::STEEL).mass.value() * Settings::default().gravity.length();
    for n in 0..30 {
        sixtieth(&mut w);
        let load = w.joint_load(joint).unwrap();
        assert!(load.force.length() < 1e-6 * weight && load.moment.length() < 1e-6 * weight, "step {n}: {load:?}");
    }
}

/// A cart, a chassis on four wheels hinged at its corners, resting on the ground: its hinges together hold up the
/// chassis's weight, as the loads read on the chassis do (statics; how four supports under a rigid chassis share it
/// is indeterminate, and friction under the wheels leaves the axles a preload).
#[test]
fn a_carts_wheel_hinges_hold_up_its_chassis() {
    let mut w = World::new(Settings::default());
    ground(&mut w);
    let chassis_shape = Shape::cuboid(DVec3::new(1.5, 0.1, 0.7));
    let chassis = w.add_body(&BodyDesc::dynamic(chassis_shape, Material::STEEL, Pose::at(DVec3::Y * 0.5))).unwrap();
    let along_z = kn_math::DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let wheel = Shape::Cylinder { half_length: kn_units::Meters::new(0.1), radius: kn_units::Meters::new(0.4) };
    let mut hinges = Vec::new();
    for (x, z) in [(1.2, 0.85), (1.2, -0.85), (-1.2, 0.85), (-1.2, -0.85)] {
        let at = DVec3::new(x, 0.4, z);
        let id = w.add_body(&BodyDesc::dynamic(wheel, Material::STEEL, Pose::new(at, along_z))).unwrap();
        let mut hinge = JointDesc::new(JointKind::Hinge { limits: None }, at - DVec3::Y * 0.5, DVec3::ZERO, DVec3::X);
        hinge.frame_parent = along_z;
        hinges.push(w.add_joint(chassis, id, &hinge).unwrap());
    }
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    let weight =
        MassProperties::of(&chassis_shape, &Material::STEEL).mass.value() * Settings::default().gravity.length();
    // Each hinge's load is the one it puts into its wheel: the chassis pushing it down.
    let held: f64 =
        hinges.iter().map(|&h| -(w.joint_frame(h).unwrap().rotation * w.joint_load(h).unwrap().force).y).sum();
    assert!((held - weight).abs() < 0.001 * weight, "the hinges hold {held} N against {weight} N");
    let mut loads: Vec<BodyLoad> = Vec::new();
    w.body_loads(chassis, &mut loads);
    let up: f64 = loads.iter().map(|l| l.force.y).sum();
    assert!((up - weight).abs() < 0.001 * weight, "{} loads hold {up} N against {weight} N", loads.len());
}

/// Inputs that are not finite are refused at the world's doors, not counted later as a solver's fault: a body with
/// a NaN velocity or pose, a teleport to one, a coupling ratio of infinity. A force or drive that is not finite is
/// not applied, and a world made with a step of no length or no substeps takes the defaults' (the determinism and
/// safety audit, R3, R6, N2).
#[test]
fn inputs_that_are_not_finite_are_refused() {
    let mut w = World::new(Settings { step: kn_units::Seconds::new(0.0), substeps: 0, ..Settings::default() });
    assert_eq!(w.settings().step.value(), 1.0 / 240.0);
    assert_eq!(w.settings().substeps, 1);
    let shape = Shape::cuboid(DVec3::splat(0.5));
    let mut bad = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.0, 1.0, 0.0)));
    bad.velocity = DVec3::new(f64::NAN, 0.0, 0.0);
    assert_eq!(w.add_body(&bad), Err(crate::limits::BodyError::NotFinite));
    let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.0, 1.0, 0.0)))).unwrap();
    let nan = Pose::at(DVec3::new(f64::NAN, 0.0, 0.0));
    assert_eq!(w.teleport(body, nan, DVec3::ZERO, DVec3::ZERO), Err(crate::TeleportError::NotFinite));
    w.apply_force(body, DVec3::new(f64::INFINITY, 0.0, 0.0), DVec3::ZERO);
    sixtieth(&mut w);
    let (v, om) = w.velocity(body).unwrap();
    assert!(v.is_finite() && om.is_finite() && v.x == 0.0, "the force was applied: {v} {om}");
    assert_eq!(w.faults(), 0);
}

/// A drive set to a value that is not a number lets its joint go and is counted, rather than leaving the last drive
/// in force (the round 10a review, finding 3): a network whose line turned NaN set its cylinder's force every step,
/// each refused, and the cylinder went on pushing with its last finite force, unreported. A 1 kg block on a level
/// slider pushed by 100 N, then given a NaN force, runs on at the speed it had.
#[test]
fn a_drive_that_is_not_a_number_lets_its_joint_go() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let base = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY)).unwrap();
    let block = Shape::cuboid(DVec3::splat(0.05));
    let kg = Material { density: kn_units::KilogramsPerCubicMeter::new(1.0 / 0.05_f64.powi(3)), ..Material::STEEL };
    let b = w.add_body(&BodyDesc::dynamic(block, kg, Pose::at(DVec3::new(0.5, 0.0, 0.0)))).unwrap();
    let slider = JointDesc::new(JointKind::Slider { limits: None }, DVec3::new(0.5, 0.0, 0.0), DVec3::ZERO, DVec3::X);
    let joint = w.add_joint(base, b, &slider).unwrap();
    let push = |f: f64| crate::Drive::Force {
        force: kn_units::Newtons::new(f),
        damping: kn_units::NewtonSecondsPerMeter::new(0.0),
    };
    for _ in 0..30 {
        w.set_joint_drive(joint, push(100.0));
        sixtieth(&mut w);
    }
    let speed = w.velocity(b).unwrap().0.x;
    for _ in 0..60 {
        w.set_joint_drive(joint, push(f64::NAN));
        sixtieth(&mut w);
    }
    let after = w.velocity(b).unwrap().0.x;
    assert!((after - speed).abs() < 1e-9, "the block went from {speed} to {after} m/s on a NaN drive");
    assert_eq!(w.refused(), 60);
    assert_eq!(w.faults(), 0);
}

/// A body asleep on the ground given a new mass wakes: its weight on its contacts has changed (a bucket being
/// filled). It stayed asleep, holding its old equilibrium under its new weight.
#[test]
fn a_sleeping_body_given_a_new_mass_wakes() {
    let mut w = World::default();
    ground(&mut w);
    let cube = Shape::cuboid(DVec3::splat(0.4));
    let b = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(0.0, 0.201, 0.0)))).unwrap();
    for _ in 0..120 {
        sixtieth(&mut w);
    }
    assert!(w.is_asleep(b), "the box did not fall asleep");
    let i = KilogramMetersSquared::new(100.0);
    w.set_mass(b, MassProperties { mass: Kilograms::new(2000.0), inertia: [i; 3], volume: CubicMeters::new(0.064) });
    assert!(!w.is_asleep(b), "the box slept on under four times its weight");
}

/// A body's loads gathered through the world's index ([`World::load_index`]) are the same loads, in the same order,
/// as [`World::body_loads`] finds by passing over every joint and contact pair: a hinged pair resting on the floor and
/// a box on one of them, every body read after a second of steps.
#[test]
fn indexed_loads_are_the_body_loads() {
    let mut w = World::new(Settings::default());
    let floor = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
    w.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::new(0.0, -0.5, 0.0)))).unwrap();
    let plank = |w: &mut World, x: f64, y: f64| {
        let d = BodyDesc::dynamic(
            Shape::cuboid(DVec3::new(1.0, 0.2, 0.4)),
            Material::STEEL,
            Pose::at(DVec3::new(x, y, 0.0)),
        );
        w.add_body(&d).unwrap()
    };
    let (a, b) = (plank(&mut w, -0.5, 0.1), plank(&mut w, 0.5, 0.1));
    let hinge = joint_here(&w, JointKind::Hinge { limits: None }, a, b, DVec3::new(0.0, 0.1, 0.0), DVec3::Z);
    w.add_joint(a, b, &hinge).unwrap();
    plank(&mut w, 0.5, 0.31);
    for _ in 0..240 {
        w.step();
    }
    let index = w.load_index();
    let (mut direct, mut indexed) = (Vec::new(), Vec::new());
    let mut read = 0;
    for body in w.bodies() {
        w.body_loads(body, &mut direct);
        w.indexed_loads(&index, body, &mut indexed);
        assert_eq!(direct, indexed, "{body:?}");
        read += direct.len();
    }
    assert!(read > 4, "only {read} loads read");
}

/// The round 19 review, risk 13: an index read after the world has stepped or been edited. A box rests on the floor
/// (its pair the first), the index is taken, the box is lifted clear and a second box set on the floor, and a step
/// makes the second's pair the first: read through the old index, the first box was given the second's loads. A
/// stale index now agrees with a fresh scan, the lifted box's loads none.
#[test]
fn a_stale_load_index_reads_what_a_fresh_scan_reads() {
    let mut w = World::new(Settings::default());
    let floor = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
    w.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::new(0.0, -0.5, 0.0)))).unwrap();
    let cube = |w: &mut World, x: f64, y: f64| {
        let d = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), Material::STEEL, Pose::at(DVec3::new(x, y, 0.0)));
        w.add_body(&d).unwrap()
    };
    let (a, c) = (cube(&mut w, 0.0, 0.2), cube(&mut w, 5.0, 10.0));
    for _ in 0..60 {
        w.step();
    }
    let index = w.load_index();
    w.teleport(a, Pose::at(DVec3::new(0.0, 10.0, 0.0)), DVec3::ZERO, DVec3::ZERO).unwrap();
    w.teleport(c, Pose::at(DVec3::new(5.0, 0.2, 0.0)), DVec3::ZERO, DVec3::ZERO).unwrap();
    w.step();
    let (mut direct, mut indexed) = (Vec::new(), Vec::new());
    for body in [a, c] {
        w.body_loads(body, &mut direct);
        w.indexed_loads(&index, body, &mut indexed);
        assert_eq!(direct, indexed, "{body:?}");
    }
    w.indexed_loads(&index, a, &mut indexed);
    assert!(indexed.is_empty(), "the lifted box read {indexed:?}");
}

/// Bodies, joints and rows made and removed over and over leave the world the size it was after the first round
/// (`world/slots.rs`), and the id of a thing removed names nothing that takes its place: a two-link arm on a post, its
/// row and its group, layers, payload and ignored pair, put in, stepped and taken out twenty times beside a box that
/// rests on the floor throughout. What takes its place has none of what was the last one's.
#[test]
fn removed_places_are_used_again_and_old_ids_name_nothing() {
    let mut w = World::new(Settings::default());
    let floor = w
        .add_body(&BodyDesc::fixed(
            Shape::cuboid(DVec3::new(20.0, 1.0, 20.0)),
            Material::STEEL,
            Pose::at(DVec3::NEG_Y * 0.5),
        ))
        .unwrap();
    let part = |at: DVec3| BodyDesc::dynamic(Shape::cuboid(DVec3::new(0.4, 0.1, 0.1)), Material::STEEL, Pose::at(at));
    let still = w.add_body(&part(DVec3::new(5.0, 0.05, 0.0))).unwrap();
    let mut old: Vec<([BodyId; 3], [JointId; 2], ExternalRowId)> = Vec::new();
    let mut size = None;
    for round in 0..20 {
        let post = w
            .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y * 2.0)))
            .unwrap();
        let [a, b] = [0.2, 0.6].map(|x| w.add_body(&part(DVec3::new(x, 2.0, 0.0))).unwrap());
        assert_eq!(w.contact_layers(a), ContactLayers::DEFAULT);
        assert!(w.body_payload(a).is_none());
        let hinge =
            |parent: DVec3, child: DVec3| JointDesc::new(JointKind::Hinge { limits: None }, parent, child, DVec3::Z);
        let shoulder = w.add_joint(post, a, &hinge(DVec3::ZERO, DVec3::NEG_X * 0.2)).unwrap();
        let elbow = w.add_joint(a, b, &hinge(DVec3::X * 0.2, DVec3::NEG_X * 0.2)).unwrap();
        let side = RowSide::Joint { joint: elbow, j: DVec3::X };
        let row = w.add_external_row(&[side], ExternalKind::Bounded { cap: 1.0, slope: 0.0, rate: 0.0 }).unwrap();
        w.set_group(a, 7);
        w.set_contact_layers(a, ContactLayers { member: 2, touches: 1 });
        w.ignore_contacts(a, floor);
        let load = Payload { mass: Kilograms::new(1.0), ..Payload::NONE };
        assert!(w.set_body_payload(a, load, DVec3::ZERO));
        for _ in 0..10 {
            w.step();
        }
        assert!(w.pose(b).unwrap().position.y < 2.0 && w.joint_motion(elbow).is_some());
        for &(bodies, joints, row) in &old {
            assert!(bodies.iter().all(|&x| w.pose(x).is_none() && !w.remove_body(x)), "round {round}");
            assert!(joints.iter().all(|&j| w.is_broken(j) && w.joint_motion(j).is_none()));
            assert!(w.external_row_force(row).is_none() && !w.remove_external_row(row));
        }
        for x in [a, post, b] {
            assert!(w.remove_body(x));
        }
        w.step();
        old.push(([post, a, b], [shoulder, elbow], row));
        let now = [w.bodies.len(), w.joints.len(), w.externals.len(), w.trees.len(), w.statics.len()];
        // The first round's joins empty a tree that its removal, the first, gives back.
        if round > 0 {
            assert_eq!(*size.get_or_insert(now), now, "round {round}");
        }
    }
    assert!(w.bodies().eq([floor, still]) && w.joints().next().is_none());
    assert!((w.pose(still).unwrap().position - DVec3::new(5.0, 0.05, 0.0)).length() < 1e-3);
}
