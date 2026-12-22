//! A hand reaching free, and a fingertip on a push button, in the world (`docs/decisions.md` §430).

use kn_math::{DQuat, DVec3};
use kn_person_body::skeleton::Side;
use kn_person_interact::grip::INDEX_PUSH;
use kn_person_interact::reach::Grip;
use kn_physics::{BodyDesc, BodyId, ExternalKind, JointDesc, JointKind, Material, Pose, RowSide, Shape, World};
use kn_units::{Meters, Radians};

use super::{stand, standing_on};
use crate::Person;

/// The button cap's centre at rest, its half size, and its travel: §2.2's press depth is 2–8 mm.
const CAP: DVec3 = DVec3::new(0.50, 1.10, 0.20);
const HALF: f64 = 0.01;
const TRAVEL: f64 = 0.004;
/// How far past the travel's end the fingertip is driven, m.
const PAST: f64 = 0.001;
/// Its return spring's force at full travel, N: a panel button's 2.8–11 N (MIL-STD-1472H).
const RETURN: f64 = 5.0;

/// The hand pointing forward, the fingertip leading.
fn hand() -> DQuat {
    DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2)
}

/// A button's cap on a panel post, sliding in along +x through its travel against a return spring.
fn button(world: &mut World) -> BodyId {
    let material = Material { friction: 0.5, ..Material::STEEL };
    let post = world
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.04)), material, Pose::at(CAP + DVec3::X * 0.05)))
        .expect("post");
    let cap = world
        .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(2.0 * HALF)), material, Pose::at(CAP)))
        .expect("cap");
    world.set_group(cap, 1);
    world.set_group(post, 1);
    let kind = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(TRAVEL)]) };
    let desc = JointDesc::new(kind, DVec3::NEG_X * 0.05, DVec3::ZERO, DVec3::X);
    let joint = world.add_joint(post, cap, &desc).expect("slider");
    let spring =
        ExternalKind::Compliant { stiffness: RETURN / TRAVEL, damping: 2.0, position: 0.0, least: -1e3, most: 1e3 };
    world.add_external_row(&[RowSide::Joint { joint, j: DVec3::X }], spring).expect("spring");
    cap
}

/// The PER-10-style press: the hand reaches 2 cm short of the button's face for 2 s, then the fingertip is driven
/// 1 mm past the travel's end over 0.6 s, held 0.6 s, and taken back 3 cm over 0.6 s. The most the button went in,
/// the most it stood in at the end, the press's peak, the fingertip's miss of the pressed point as it lands and the
/// largest while it pushes, and the steps.
fn press_it() -> (f64, f64, f64, (f64, f64), u32) {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let cap = button(&mut world);
    let face = CAP - DVec3::X * HALF;
    let step = |world: &mut World, person: &mut Person, depth: f64| {
        let mut posture = person.standing_posture(world, DVec3::X);
        let grip = Grip { point: face + DVec3::X * depth, hand: hand() };
        let r = person.free_reach_posture(world, Side::Right, &grip, Radians::new(0.3), &mut posture);
        if std::env::var("BDBG").is_ok() {
            let t = person.grip_point(world, Side::Right).unwrap();
            eprintln!("{} miss {:?}", r.is_ok(), (t - grip.point) * 1e3);
        }
        person.hold(world, &posture);
        world.step();
    };
    for _ in 0..480 {
        step(&mut world, &mut person, -0.02);
    }
    let press = person.press(&mut world, Side::Right, cap, face, (DVec3::X, INDEX_PUSH.value())).expect("press");
    let ramp = |x: f64| {
        let x = x.clamp(0.0, 1.0);
        x * x * x * (10.0 - 15.0 * x + 6.0 * x * x)
    };
    let (mut deepest, mut peak, mut landed, mut miss) = (0.0_f64, 0.0_f64, None, 0.0_f64);
    let mut end = 0.0;
    for k in 0..480 {
        let s = f64::from(k) / 144.0;
        let depth = -0.02 + (0.02 + TRAVEL + PAST) * ramp(s) - (0.03 + TRAVEL + PAST) * ramp(s - 2.0);
        step(&mut world, &mut person, depth);
        let travel = world.pose(cap).expect("cap").position.x - CAP.x;
        deepest = deepest.max(travel);
        end = travel;
        let f = press.force(&world);
        peak = peak.max(f);
        if f > 0.5 {
            landed.get_or_insert(press.miss(&world));
            miss = miss.max(press.miss(&world));
        }
    }
    (deepest, end, peak, (landed.expect("a push"), miss), person.steps_taken())
}

/// A push button pressed by the standing person's fingertip: driven to the end of its 4 mm travel against its 5 N
/// spring, the push within the fingertip's cap, the fingertip landing within 3 mm of the pressed point, the button back
/// out once the finger is taken away, and no step. The push then bends the arm, which carries the fingertip up to 6 mm
/// over the 20 mm cap: the reach trims its miss too slowly for a press (decision §553).
#[test]
fn presses_a_button() {
    let (deepest, end, peak, (landed, miss), steps) = press_it();
    eprintln!(
        "button: in {:.2} mm, back to {:.2} mm, peak push {peak:.1} N, landed {:.2} mm off, miss {:.2} mm, steps {steps}",
        deepest * 1e3,
        end * 1e3,
        landed * 1e3,
        miss * 1e3
    );
    assert!(deepest > TRAVEL - 2e-4 && end < 5e-4, "{deepest} {end}");
    assert!(peak > RETURN && peak <= INDEX_PUSH.value() + 1e-6, "{peak}");
    assert!(landed < 3e-3 && miss < 6e-3 && steps == 0, "{landed} {miss} {steps}");
}

/// A hand reaching free, nothing in it: held 3 s at each of four grips around the front of the standing person, the
/// grip point's largest miss over the last 1.5 s. Measured (`docs/decisions.md` §430): untrimmed, 13–21 mm (§420's
/// 17 mm); trimmed by the miss, within 2 mm.
#[test]
fn a_free_hand_reaches_within_3_mm() {
    let grips = [
        (Side::Right, DVec3::new(0.45, 1.1, 0.2)),
        (Side::Right, DVec3::new(0.4, 1.3, 0.25)),
        (Side::Right, DVec3::new(0.5, 1.2, 0.35)),
        (Side::Left, DVec3::new(0.45, 1.0, -0.2)),
    ];
    for (side, point) in grips {
        let (mut world, mut person) = standing_on(DVec3::Y);
        stand(&mut world, &mut person, 240);
        let mut worst = 0.0_f64;
        for k in 0..720 {
            let mut posture = person.standing_posture(&world, DVec3::X);
            let grip = Grip { point, hand: hand() };
            person.free_reach_posture(&world, side, &grip, Radians::new(0.3), &mut posture).expect("reach");
            person.hold(&mut world, &posture);
            world.step();
            if k >= 360 {
                worst = worst.max((person.grip_point(&world, side).expect("grip") - point).length());
            }
        }
        eprintln!("{side:?} hand at {point:?}: within {:.2} mm, steps {}", worst * 1e3, person.steps_taken());
        assert!(worst < 3e-3 && person.steps_taken() == 0, "{worst}");
    }
}
