//! PER-10 in the world: a hand on a lever.

use kn_math::{DQuat, DVec3};
use kn_person_body::skeleton::Side;
use kn_person_body::{Build, Layout};
use kn_person_interact::reach::Grip;
use kn_person_motion::limb::Refusal;
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, JointDesc, JointKind, Material, Pose, RowSide, Settings, Shape, World,
};
use kn_units::Radians;

use super::{floor, layout_ankle, stand, standing_on};
use crate::{Person, SpawnError};

/// The lever's pivot, its length to the knob, and its stroke toward the person.
const PIVOT: DVec3 = DVec3::new(0.45, 0.95, 0.2);
const LENGTH: f64 = 0.30;
const STROKE: f64 = 40.0 * core::f64::consts::PI / 180.0;
/// The steps the hand takes to close on the knob after grasping it, 0.1 s.
const CLOSING: u32 = 24;
/// The hand along the bar, pointing forward.
fn hand() -> DQuat {
    DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2)
}

/// The knob at lever angle `a` (toward the person positive).
fn knob(a: f64) -> DVec3 {
    PIVOT + DQuat::from_rotation_z(a) * DVec3::new(0.0, LENGTH, 0.0)
}

/// An upright lever on a fixed post, hinged at its foot about +z, a 20 N return spring at the knob at full stroke;
/// welded instead when `seized`.
fn lever(world: &mut World, seized: bool) -> BodyId {
    let material = Material { friction: 0.7, ..Material::STEEL };
    let post = world
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), material, Pose::at(PIVOT - DVec3::Y * 0.05)))
        .expect("post");
    let centre = PIVOT + DVec3::Y * (0.5 * LENGTH);
    let bar = world
        .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::new(0.03, LENGTH, 0.03)), material, Pose::at(centre)))
        .expect("bar");
    world.set_group(bar, 1);
    world.set_group(post, 1);
    let kind = if seized {
        JointKind::Fixed
    } else {
        JointKind::Hinge { limits: Some([Radians::new(0.0), Radians::new(STROKE)]) }
    };
    let desc = JointDesc::new(kind, DVec3::Y * 0.05, DVec3::new(0.0, -0.5 * LENGTH, 0.0), DVec3::Z);
    let joint = world.add_joint(post, bar, &desc).expect("hinge");
    if !seized {
        let k = 20.0 * LENGTH / STROKE;
        let spring = ExternalKind::Compliant { stiffness: k, damping: 0.5, position: 0.0, least: -1e3, most: 1e3 };
        world.add_external_row(&[RowSide::Joint { joint, j: DVec3::X }], spring).expect("spring");
    }
    bar
}

/// What came of working the lever.
struct Worked {
    /// The grip point's distance from the knob after reaching, before grasping, m.
    reached: f64,
    /// The largest slip of the grip on the knob while working it, once closed, m.
    slip: f64,
    /// The lever's angle at the end, rad.
    angle: f64,
    /// The largest force along the pull's row, N.
    pull: f64,
    /// Whether everything stayed finite.
    finite: bool,
    /// Steps taken.
    steps: u32,
}

/// Reaches the knob for 1 s, grasps it (the pull's row along x capped at 150 N, the others at 550 N), draws it
/// through its stroke over 2 s, holds 0.5 s.
fn work(seized: bool) -> Worked {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let bar = lever(&mut world, seized);
    let step = |world: &mut World, person: &mut Person, a: f64| {
        let mut posture = person.standing_posture(world, DVec3::X);
        let grip = Grip { point: knob(a), hand: hand() };
        let _ = person.reach_posture(world, Side::Right, &grip, Radians::new(0.3), &mut posture);
        person.hold(world, &posture);
        world.step();
    };
    for _ in 0..240 {
        step(&mut world, &mut person, 0.0);
    }
    let reached = (person.grip_point(&world, Side::Right).expect("grip") - knob(0.0)).length();
    let grasp = person.grasp(&mut world, Side::Right, bar, knob(0.0), [150.0, 550.0, 550.0]).expect("grasp");
    let (mut slip, mut pull, mut finite) = (0.0_f64, 0.0_f64, true);
    for k in 0..600 {
        let s = (f64::from(k) / 480.0).min(1.0);
        let a = STROKE * s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
        step(&mut world, &mut person, a);
        // The hand closes on the knob over its first 0.1 s (the reach left it within a couple of centimetres).
        if k >= CLOSING {
            slip = slip.max(grasp.slip(&world));
        }
        let f = grasp.force(&world);
        pull = pull.max(f.x.abs());
        finite &= f.is_finite() && person.centre_of_mass(&world).0.is_finite();
    }
    let up = world.pose(bar).expect("bar").rotation * DVec3::Y;
    Worked { reached, slip, angle: (-up.x).atan2(up.y), pull, finite, steps: person.steps_taken() }
}

/// PER-10 (a): a free lever on a 20 N spring is drawn through its full 40° stroke by the standing person's right
/// hand, the grip on the knob within 3 mm once the hand has closed on it; (b) a seized one is pulled at the hand's
/// 150 N and no harder, everything finite.
#[test]
fn per10_hand_on_a_lever() {
    let free = work(false);
    let seized = work(true);
    eprintln!(
        "free: reached within {:.1} mm, slip {:.2} mm, angle {:.1}°, pull {:.1} N, steps {}; seized: pull {:.2} N, slip {:.1} mm, finite {}, steps {}",
        free.reached * 1e3,
        free.slip * 1e3,
        free.angle.to_degrees(),
        free.pull,
        free.steps,
        seized.pull,
        seized.slip * 1e3,
        seized.finite,
        seized.steps
    );
    assert!(free.reached < 0.03 && free.slip < 3e-3, "{} {}", free.reached, free.slip);
    assert!(free.angle > STROKE - 1_f64.to_radians(), "{}", free.angle.to_degrees());
    assert!(free.finite && free.steps == 0);
    assert!(seized.finite);
    assert!(seized.pull <= 150.0 + 1e-6 && seized.pull > 149.0, "{}", seized.pull);
}

/// A handwheel's centre, its rim's radius, and the turn asked of it.
const HUB: DVec3 = DVec3::new(0.42, 1.15, 0.0);
const RIM: f64 = 0.19;
const TURN: f64 = 90.0 * core::f64::consts::PI / 180.0;

/// The rim's point at `a` from 3 o'clock, the wheel turned by `turn` about its axis (+x, toward the person's front).
fn rim(a: f64, turn: f64) -> DVec3 {
    HUB + DQuat::from_rotation_x(turn) * DVec3::new(0.0, a.sin() * RIM, a.cos() * RIM)
}

/// Hands on a handwheel: both grasp the rim at 9 and 3 o'clock and turn it 90° over 2 s, hold it 1 s and turn it back,
/// the arms reaching along the rim; the most either grip slips on the rim once closed, the wheel's turn at the end of
/// the hold, and the steps.
fn turn_wheel() -> (f64, f64, u32) {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let material = Material { friction: 0.7, ..Material::STEEL };
    let post = world
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.04)), material, Pose::at(HUB + DVec3::X * 0.1)))
        .expect("post");
    let wheel = world
        .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::new(0.02, 2.0 * RIM, 2.0 * RIM)), material, Pose::at(HUB)))
        .expect("wheel");
    world.set_group(wheel, 1);
    world.set_group(post, 1);
    let desc = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::NEG_X * 0.1, DVec3::ZERO, DVec3::X);
    world.add_joint(post, wheel, &desc).expect("hinge");
    let sides = [(Side::Left, core::f64::consts::PI), (Side::Right, 0.0)];
    let step = |world: &mut World, person: &mut Person, turn: f64| {
        let mut posture = person.standing_posture(world, DVec3::X);
        for (side, at) in sides {
            let grip = Grip { point: rim(at, turn), hand: hand() };
            let _ = person.reach_posture(world, side, &grip, Radians::new(0.3), &mut posture);
        }
        person.hold(world, &posture);
        world.step();
    };
    for _ in 0..240 {
        step(&mut world, &mut person, 0.0);
    }
    let grasps =
        sides.map(|(side, at)| person.grasp(&mut world, side, wheel, rim(at, 0.0), [100.0; 3]).expect("grasp"));
    let (mut slip, mut far) = (0.0_f64, 0.0_f64);
    for k in 0..1200 {
        // Up over 2 s, held 1 s, back over 2 s.
        let s = f64::from(k) / 480.0;
        let ramp = |x: f64| {
            let x = x.clamp(0.0, 1.0);
            x * x * x * (10.0 - 15.0 * x + 6.0 * x * x)
        };
        let turn = TURN * (ramp(s) - ramp(s - 1.5));
        step(&mut world, &mut person, turn);
        if k >= CLOSING {
            slip = slip.max(grasps.iter().map(|g| g.slip(&world)).fold(0.0, f64::max));
        }
        if k == 719 {
            let r = world.pose(wheel).expect("wheel").rotation * DVec3::Y;
            far = r.z.atan2(r.y);
        }
    }
    (slip, far, person.steps_taken())
}

/// Hands track a handwheel: turned 90° and back with both hands on its rim, each grip within 3 mm of the rim once
/// closed; the arms, reaching low and across at the far end, bring the wheel past 75° (`docs/decisions.md` §422:
/// 80.7°).
#[test]
fn hands_track_a_wheel() {
    let (slip, turn, steps) = turn_wheel();
    eprintln!("wheel: slip {:.2} mm, turned {:.1}°, steps {steps}", slip * 1e3, turn.to_degrees());
    assert!(slip < 3e-3, "{slip}");
    assert!(turn.abs() > 75_f64.to_radians(), "{}", turn.to_degrees());
    assert_eq!(steps, 0);
}

/// Never through a wall (`docs/fidelity.md`, #147). A knob an arm's reach ahead is refused with a wall between it and
/// the shoulder, and the hand never goes to it; with the wall gone, or low enough to reach over, it is reached. A knob
/// behind a panel the hand has come up against cannot be grasped, and with the panel gone it can.
#[test]
fn a_hand_does_not_reach_through_a_wall() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let bar = lever(&mut world, false);
    let grip = Grip { point: knob(0.0), hand: hand() };
    let mut tries = |world: &World| {
        let mut posture = person.standing_posture(world, DVec3::X);
        person.reach_posture(world, Side::Right, &grip, Radians::new(0.3), &mut posture).map(|_| ())
    };
    assert_eq!(tries(&world), Ok(()));
    let wall = |world: &mut World, height: f64| {
        let shape = Shape::cuboid(DVec3::new(0.02, height, 1.0));
        let at = Pose::at(DVec3::new(0.3, 0.5 * height, 0.2));
        world.add_body(&BodyDesc::fixed(shape, Material::STEEL, at)).expect("wall")
    };
    let tall = wall(&mut world, 2.0);
    assert_eq!(tries(&world), Err(Refusal::Blocked));
    world.remove_body(tall);
    let low = wall(&mut world, 0.9);
    assert_eq!(tries(&world), Ok(()));
    world.remove_body(low);
    // A panel half way from the hand to the knob.
    let hand_at = person.grip_point(&world, Side::Right).expect("grip");
    let half_way = Pose::at(hand_at.lerp(knob(0.0), 0.5));
    let panel = BodyDesc::fixed(Shape::cuboid(DVec3::new(0.01, 0.5, 0.5)), Material::STEEL, half_way);
    let panel = world.add_body(&panel).expect("panel");
    let caps = [150.0, 550.0, 550.0];
    assert_eq!(person.grasp(&mut world, Side::Right, bar, knob(0.0), caps), Err(SpawnError::Blocked));
    world.remove_body(panel);
    assert!(person.grasp(&mut world, Side::Right, bar, knob(0.0), caps).is_ok());
}

/// Both hands come to a rail in front of a person facing any way, as they do of one facing +x (§635).
#[test]
fn hands_reach_ahead_facing_any_way() {
    for degrees in [0.0_f64, 75.0, 180.0, 285.0] {
        let turn = DQuat::from_rotation_y(degrees.to_radians());
        let mut world = World::new(Settings::default());
        let layout = Layout::standing(Build::REFERENCE);
        let mut person = Person::spawn(&mut world, layout, Pose::new(DVec3::ZERO, turn), DVec3::Y, 1).expect("person");
        let ankles = person.ankles(&world).expect("ankles");
        let ground = ankles.y - layout_ankle(&person);
        floor(&mut world, DVec3::Y * ground, DVec3::Y);
        let grips = [(Side::Left, -0.22), (Side::Right, 0.22)]
            .map(|(side, z)| (side, DVec3::Y * (ground + 1.1) + turn * DVec3::new(0.4, 0.0, z)));
        for _ in 0..360 {
            let mut posture = person.standing_posture(&world, turn * DVec3::X);
            for (side, point) in grips {
                let grip = Grip { point, hand: turn * hand() };
                let reached = person.reach_posture(&world, side, &grip, Radians::new(0.3), &mut posture);
                assert!(reached.is_ok(), "facing {degrees}°: {reached:?}");
            }
            person.hold(&mut world, &posture);
            world.step();
        }
        for (side, point) in grips {
            let miss = (person.grip_point(&world, side).expect("grip") - point).length();
            eprintln!("facing {degrees}°: {side:?} hand {:.1} mm off", miss * 1e3);
            assert!(miss < 0.03, "facing {degrees}°: {miss}");
        }
    }
}
