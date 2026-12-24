//! Turning, walking and on the spot (`docs/decisions.md` §582).

use kn_math::{DQuat, DVec3};
use kn_person_body::{Build, Joint, Layout, Segment};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::MetersPerSecond;

use super::{standing_on, standing_on_a_plain};
use crate::Person;

/// What came of a turn.
#[derive(Debug)]
struct Turned {
    /// The way the pelvis faces at the end, degrees to the left of the start.
    faces: f64,
    /// When the pelvis and both feet first faced within 10° of the heading asked, s after it was asked.
    took: Option<f64>,
    /// The way the centre of mass went over the last 2 s, degrees to the left of the start, and its speed, m/s.
    goes: (f64, f64),
    /// How far the centre of mass came from where it was as the turn was asked, m.
    strayed: f64,
    /// The centre of mass's least height, m.
    lowest: f64,
    /// Whether the person stands on both feet, still, at the end.
    standing: bool,
}

/// `v` on the ground plane, degrees to the left of +x.
fn degrees(v: DVec3) -> f64 {
    (-v.z).atan2(v.x).to_degrees()
}

/// The least turn between two headings, degrees.
fn apart(a: f64, b: f64) -> f64 {
    ((a - b + 540.0).rem_euclid(360.0) - 180.0).abs()
}

/// Walks along +x at `speed` for `before` s, then is asked for the heading `turn` degrees to the left, for `after` s.
fn turned(speed: f64, turn: f64, before: f64, after: f64) -> Turned {
    let (mut world, mut person) = standing_on_a_plain(DVec3::Y);
    let start = [Segment::Pelvis, Segment::FootLeft, Segment::FootRight]
        .map(|s| (s, world.pose(person.body(s).expect("body")).expect("pose").rotation));
    let faces = |world: &kn_physics::World, person: &Person, i: usize| {
        let (s, from) = start[i];
        degrees(world.pose(person.body(s).expect("body")).expect("pose").rotation * from.inverse() * DVec3::X)
    };
    let dt = world.settings().step.value();
    let steps = |s: f64| (0_u32..).find(|n| f64::from(*n) * dt >= s).expect("steps");
    let (first, last) = (steps(before), steps(before + after));
    let asked = DQuat::from_rotation_y(turn.to_radians()) * DVec3::X;
    let (mut from, mut late) = (DVec3::ZERO, DVec3::ZERO);
    let mut out = Turned { faces: 0.0, took: None, goes: (0.0, 0.0), strayed: 0.0, lowest: 9.0, standing: false };
    for n in 0..last {
        let heading = if n < first { DVec3::X } else { asked };
        let posture = person.walking_posture(&world, heading, MetersPerSecond::new(speed), &|_: f64, _: f64| 0.0);
        person.hold(&mut world, &posture);
        world.step();
        let c = person.centre_of_mass(&world).0;
        out.lowest = out.lowest.min(c.y);
        if n == first {
            from = c;
        }
        if n + steps(2.0) == last {
            late = c;
        }
        if n >= first {
            out.strayed = out.strayed.max((c - from).with_y(0.0).length());
            if out.took.is_none() && (0..3).all(|i| apart(faces(&world, &person, i), turn) < 10.0) {
                out.took = Some(f64::from(n - first) * dt);
            }
        }
    }
    let (c, v) = person.centre_of_mass(&world);
    out.faces = faces(&world, &person, 0);
    out.goes = (degrees(c - late), (c - late).with_y(0.0).length() / 2.0);
    out.standing = person.is_standing() && v.length() < 0.05;
    out
}

/// A walking person turns to a heading 45°, 90° or 180° to either side, at a slow to a fast walk, and
/// walks on along it.
#[test]
fn walks_round_corners() {
    for (speed, turn, seconds) in [
        (0.5, 90.0, 9.0),
        (0.5, -180.0, 16.0),
        (0.9, 45.0, 6.0),
        (0.9, -90.0, 9.0),
        (1.2, 90.0, 9.0),
        (1.3, -45.0, 6.0),
    ] {
        let r = turned(speed, turn, 3.0, seconds);
        eprintln!("{turn}° at {speed} m/s: {r:?}");
        assert!(r.lowest > 0.85, "{turn}° at {speed}: {r:?}");
        assert!(apart(r.goes.0, turn) < 20.0 && r.goes.1 > 0.7 * speed, "{turn}° at {speed}: {r:?}");
    }
}

/// A standing person turns on the spot to face any way, a foot at a time, and stands still there.
#[test]
fn turns_on_the_spot() {
    for turn in [30.0, -60.0, 90.0, -135.0, 180.0] {
        let r = turned(0.0, turn, 0.5, 11.0);
        eprintln!("{turn}° on the spot: {r:?}");
        assert!(r.lowest > 0.92 && r.standing, "{turn}°: {r:?}");
        assert!(apart(r.faces, turn) < 10.0 && r.strayed < 0.5, "{turn}°: {r:?}");
        assert!(r.took.is_some_and(|t| t < 1.0 + f64::abs(turn) / 13.0), "{turn}°: {r:?}");
    }
}

/// A heading that is already faced changes nothing: a walk along it goes exactly as one never asked to turn.
#[test]
fn a_faced_heading_is_no_turn() {
    let run = |heading: DVec3| {
        let (mut world, mut person) = standing_on(DVec3::Y);
        for _ in 0..480 {
            let posture = person.walking_posture(&world, heading, MetersPerSecond::new(0.8), &|_: f64, _: f64| 0.0);
            person.hold(&mut world, &posture);
            world.step();
        }
        person.centre_of_mass(&world).0
    };
    assert_eq!(run(DVec3::X), run(DVec3::X * 3.0));
}

/// A standing person steps to a place 0.4 m to the side, ahead or behind, or turns to it, and stands within 5 cm of it.
#[test]
fn steps_to_a_place_near_by() {
    for (x, z, turn) in [(0.0, 0.4, 0.0_f64), (0.4, 0.0, 0.0), (-0.4, 0.0, 0.0), (0.2, -0.3, -90.0), (0.0, 0.0, 90.0)] {
        let (mut world, mut person) = standing_on(DVec3::Y);
        let place = person.ankles(&world).expect("ankles") + DVec3::new(x, 0.0, z);
        let heading = DQuat::from_rotation_y(turn.to_radians()) * DVec3::X;
        let (mut there, mut lowest) = (None, 9.0_f64);
        for n in 0..3600_u32 {
            let posture = person.placing_posture(&world, place, heading, &|_: f64, _: f64| 0.0);
            person.hold(&mut world, &posture);
            world.step();
            lowest = lowest.min(person.centre_of_mass(&world).0.y);
            if there.is_none() && person.stands_at(&world, place, heading) {
                there = Some(f64::from(n) / 240.0);
            }
        }
        let miss = (person.ankles(&world).expect("ankles") - place).with_y(0.0).length();
        eprintln!("place ({x}, {z}) {turn}°: there at {there:?} s, {miss:.3} m off at the end, lowest {lowest:.2}");
        assert!(person.stands_at(&world, place, heading) && miss < 0.05 && lowest > 0.92, "({x}, {z}, {turn})");
    }
}

/// Turned a little, up to 20°, they step to the place and stand there: every one of these fell once (`docs/decisions.md`
/// §958, §959).
#[test]
fn steps_to_a_place_while_turning() {
    for (ahead, aside, turn, friction) in [
        (0.3145, 0.0, 0.0766, 0.775),
        (0.4888, 0.0, 0.0743, 0.815),
        (0.3787, 0.0, 0.0763, 0.749),
        (0.4809, 0.0, 0.1016, 0.648),
        (0.2791, 0.0, 0.0905, 0.662),
        (0.3485, 0.0, 0.1332, 0.783),
        (0.2445, 0.0, 0.1472, 0.565),
        (0.3418, 0.0, -0.3027, 0.649),
        (0.7659, -0.0481, 0.2512, 0.680),
        (0.5665, -0.0074, -0.3144, 0.808),
        (0.6114, -0.0213, 0.1947, 0.752),
    ] {
        let mut world = World::new(Settings::default());
        let at = Pose { position: DVec3::ZERO, rotation: DQuat::from_rotation_y(turn) };
        let mut person = Person::spawn(&mut world, Layout::standing(Build::REFERENCE), at, DVec3::Y, 1).expect("spawn");
        let ankles = person.ankles(&world).expect("ankles");
        let floor = ankles.y - person.layout().joint(Joint::AnkleLeft).expect("ankle").anchor.y;
        let ground = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
        let material = Material { friction, ..Material::CONCRETE };
        world.add_body(&BodyDesc::fixed(ground, material, Pose::at(DVec3::Y * (floor - 0.5)))).expect("floor");
        let place = ankles + DVec3::new(ahead, 0.0, aside);
        let (mut there, mut lowest) = (None, f64::INFINITY);
        for n in 0_u32..8 * 240 {
            // Asked once they have stood a moment.
            let posture = if n < 60 {
                person.balance_posture(&world, at.rotation * DVec3::X)
            } else {
                person.placing_posture(&world, place, DVec3::X, &move |_: f64, _: f64| floor)
            };
            person.hold(&mut world, &posture);
            world.step();
            lowest = lowest.min(person.centre_of_mass(&world).0.y - floor);
            if there.is_none() && person.stands_at(&world, place, DVec3::X) {
                there = Some(f64::from(n) / 240.0);
            }
        }
        eprintln!("{ahead} m ahead, {turn} rad: there after {there:?} s, lowest {lowest:.2} m");
        assert!(there.is_some() && lowest > 0.85, "{ahead} {aside} {turn}");
    }
}
