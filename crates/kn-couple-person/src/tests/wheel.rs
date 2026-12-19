//! PER-10 (c) in the world: a handwheel turned hand over hand (`docs/decisions.md` §429).

use kn_math::{DQuat, DVec3};
use kn_person_body::skeleton::Side;
use kn_person_interact::reach::Grip;
use kn_person_interact::wheel::Wheel;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_units::{Radians, Seconds};

use super::{stand, standing_on};
use crate::Person;
use crate::hands::Grasp;

/// The wheel's hub and its rim's radius: §422's handwheel.
const HUB: DVec3 = DVec3::new(0.42, 1.15, 0.0);
const RIM: f64 = 0.19;
/// How fast the wheel is asked round, rad/s.
const RATE: f64 = 1.0;
/// The steps a hand takes to close on the rim after it grips, 0.1 s.
const CLOSING: u32 = 24;
/// A grip on the rim's caps, N: §2.2's rim force on every axis.
const CAPS: [f64; 3] = [100.0; 3];

/// The rim's point at `a` round from 3 o'clock, counter-clockwise as the person sees it, world.
fn rim(a: f64) -> DVec3 {
    HUB + DVec3::new(0.0, a.sin() * RIM, a.cos() * RIM)
}

/// The hand along the rim's tangent, pointing forward.
fn hand() -> DQuat {
    DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2)
}

/// A handwheel on a fixed post, free on its hinge about +x.
fn handwheel(world: &mut World) -> BodyId {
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
    wheel
}

/// The wheel's turn counter-clockwise as the person sees it, in (−π, π].
fn turned(world: &World, wheel: BodyId) -> f64 {
    let r = world.pose(wheel).expect("wheel").rotation * DVec3::Z;
    r.y.atan2(r.z)
}

/// What came of turning the wheel.
struct Turned {
    /// The most a holding grip slid on the rim once closed, m.
    slip: f64,
    /// The steps with no hand on the rim.
    lonely: u32,
    /// The hands' re-grips.
    regrips: u32,
    /// The wheel's turn at the end, and the law's, rad.
    end: (f64, f64),
    /// The capture steps taken.
    steps: u32,
}

/// Reaches the rim at 9 and 3 o'clock for 1 s, grips it, then asks the wheel to `goal` (rad) at [`RATE`] and holds it
/// 1 s: `kn-person-interact`'s wheel says which hand holds and where; a hand that lets go goes home and grips the rim
/// again there; each arm reaches its hand's place on the rim.
fn hand_over_hand(goal: f64) -> Turned {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let wheel = handwheel(&mut world);
    let mut law = Wheel::default();
    let sides = [Side::Left, Side::Right];
    let step = |world: &mut World, person: &mut Person, law: &Wheel| {
        let mut posture = person.standing_posture(world, DVec3::X);
        for (side, h) in sides.iter().zip(law.hands) {
            let at = if h.holds() { h.on + law.angle } else { h.home };
            let grip = Grip { point: rim(at), hand: hand() };
            let _ = person.reach_posture(world, *side, &grip, Radians::new(0.3), &mut posture);
        }
        person.hold(world, &posture);
        world.step();
    };
    for _ in 0..240 {
        step(&mut world, &mut person, &law);
    }
    let mut grasps: [Option<(Grasp, u32)>; 2] = [None, None];
    for (slot, (side, h)) in grasps.iter_mut().zip(sides.iter().zip(law.hands)) {
        *slot = Some((person.grasp(&mut world, *side, wheel, rim(h.home), CAPS).expect("grasp"), 0));
    }
    let dt = world.settings().step.value();
    let (mut slip, mut lonely, mut unwrapped, mut last) = (0.0_f64, 0_u32, 0.0_f64, turned(&world, wheel));
    let n = (1..).find(|k| f64::from(*k) * dt >= goal.abs() / RATE + 1.0).unwrap_or(1);
    for _ in 0..n {
        let asked = law.angle + (goal - law.angle).clamp(-RATE * dt, RATE * dt);
        law.turn(Radians::new(asked), Seconds::new(dt));
        for (i, (slot, h)) in grasps.iter_mut().zip(law.hands.iter_mut()).enumerate() {
            match (slot.as_ref(), h.holds()) {
                (Some((g, _)), false) => {
                    g.release(&mut world);
                    *slot = None;
                }
                (None, true) => {
                    // The hand takes the rim at home on the wheel as it stands, which lags the law's: the law's grip
                    // is moved to where the hand took it, so the arm leads the wheel by the turn asked since, and the
                    // lag does not grow with each re-grip.
                    let side = sides.get(i).copied().unwrap_or(Side::Right);
                    *slot = Some((person.grasp(&mut world, side, wheel, rim(h.home), CAPS).expect("grasp"), 0));
                    h.on = h.home - unwrapped;
                }
                _ => {}
            }
        }
        step(&mut world, &mut person, &law);
        let now = turned(&world, wheel);
        let d = now - last;
        unwrapped += d - core::f64::consts::TAU * (d / core::f64::consts::TAU).round();
        last = now;
        if grasps.iter().all(Option::is_none) {
            lonely += 1;
        }
        for (g, held) in grasps.iter_mut().flatten() {
            *held += 1;
            if *held > CLOSING {
                slip = slip.max(g.slip(&world));
            }
        }
    }
    Turned { slip, lonely, regrips: law.regrips, end: (unwrapped, law.angle), steps: person.steps_taken() }
}

/// PER-10 (c) in the world: the standing person turns a handwheel a full turn each way hand over hand. One hand
/// always holds, the hands re-grip in turn, each grip within 3 mm of the rim while it holds, no step.
#[test]
fn per10c_hand_over_hand_in_the_world() {
    for goal in [360.0_f64, -360.0] {
        let t = hand_over_hand(goal.to_radians());
        eprintln!(
            "{goal}°: slip {:.2} mm, lonely {}, regrips {}, wheel at {:.1}° (law {:.1}°), steps {}",
            t.slip * 1e3,
            t.lonely,
            t.regrips,
            t.end.0.to_degrees(),
            t.end.1.to_degrees(),
            t.steps
        );
        assert!(t.slip < 3e-3 && t.lonely == 0 && t.steps == 0, "{goal}°");
        assert!(t.regrips >= 4, "{}", t.regrips);
        assert!((t.end.0 - t.end.1).abs() < 20_f64.to_radians(), "{:?}", t.end);
    }
}
