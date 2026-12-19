//! PER-10 in the world: a hand on a lever.

use kn_math::{DQuat, DVec3};
use kn_person_body::skeleton::Side;
use kn_person_interact::reach::Grip;
use kn_physics::{BodyDesc, BodyId, ExternalKind, JointDesc, JointKind, Material, Pose, RowSide, Shape, World};
use kn_units::Radians;

use super::{stand, standing_on};
use crate::Person;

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
