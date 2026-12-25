//! Running in the world (`docs/decisions.md` §1265).

use kn_math::{DQuat, DVec3};
use kn_person_body::Segment;
use kn_person_motion::gait::Running;
use kn_physics::{BodyDesc, Material, Pose, Shape, World};
use kn_units::MetersPerSecond;

use super::{stand, standing_on};
use crate::Person;

/// What a stretch of a run came to.
#[derive(Debug)]
struct Ran {
    /// The centre of mass at its end, and its velocity.
    at: DVec3,
    v: DVec3,
    /// The mean velocity over its last half.
    mean: DVec3,
    /// The lowest the centre of mass went, and how far the trunk tipped from upright, rad.
    lowest: f64,
    tipped: f64,
    /// The ground's mean and greatest push over its last half, over the weight, and the share of the time nothing touched.
    push: [f64; 2],
    flight: f64,
}

/// The reference person standing on a long floor that rises `grade` along +x, and its height.
fn on_a_track(grade: f64) -> (World, Person, impl Fn(f64, f64) -> f64) {
    let normal = DVec3::new(-grade, 1.0, 0.0).normalize();
    let (mut world, mut person) = standing_on(normal);
    let under = person.ankles(&world).unwrap() - normal * person.sole_plan().ankle.value();
    let track = Shape::cuboid(DVec3::new(400.0, 1.0, 400.0));
    let material = Material { friction: 0.7, ..Material::CONCRETE };
    let at = Pose { position: under - normal * 0.5, rotation: DQuat::from_rotation_arc(DVec3::Y, normal) };
    world.add_body(&BodyDesc::fixed(track, material, at)).unwrap();
    stand(&mut world, &mut person, 240);
    (world, person, move |x, _| under.y + grade * (x - under.x))
}

/// Runs for `seconds` along `heading` at `speed`.
fn run(
    world: &mut World,
    person: &mut Person,
    (heading, speed): (DVec3, f64),
    seconds: u32,
    ground: &impl Fn(f64, f64) -> f64,
) -> Ran {
    let (mut lowest, mut tipped, mut sum, mut most, mut off) = (f64::INFINITY, 0.0_f64, 0.0, 0.0_f64, 0);
    let mut half = DVec3::ZERO;
    let n = 240 * seconds;
    let mut touches = Vec::new();
    for k in 0..n {
        let posture = person.running_posture(world, heading, MetersPerSecond::new(speed), ground);
        person.hold(world, &posture);
        world.step();
        let (c, _) = person.centre_of_mass(world);
        let torso = world.pose(person.body(Segment::Torso).unwrap()).unwrap().rotation;
        let up = torso * person.spawned[Segment::Torso.index()].inverse() * DVec3::Y;
        lowest = lowest.min(c.y - ground(c.x, c.z));
        tipped = tipped.max(up.angle_between(DVec3::Y));
        let mut push = 0.0;
        for f in [Segment::FootLeft, Segment::FootRight] {
            touches.clear();
            world.touches(person.body(f).unwrap(), &mut touches);
            push += touches.iter().map(|t| t.force.y).sum::<f64>() / (80.0 * 9.806_65);
        }
        if k == n / 2 {
            half = c;
        }
        if k >= n / 2 {
            sum += push;
            most = most.max(push);
            off += u32::from(push < 1e-6);
        }
    }
    let (at, v) = person.centre_of_mass(world);
    let half_time = f64::from(n - n / 2);
    Ran {
        at,
        v,
        mean: (at - half) / (half_time / 240.0),
        lowest,
        tipped,
        push: [sum / half_time, most],
        flight: f64::from(off) / half_time,
    }
}

/// From standing, 14 s at 2.4, 3.8 and 6 m/s: they set off walking, run, and hold the speed asked, or on level ground the
/// [`Running::fastest`] of a body of this strength. The ground's mean push is their weight, for the body neither rises nor sinks,
/// and nothing touches it for the aerial share of the step.
#[test]
fn runs_at_the_speed_asked() {
    for asked in [2.4, 3.8, 6.0] {
        let (mut world, mut person, ground) = on_a_track(0.0);
        let r = run(&mut world, &mut person, (DVec3::X, asked), 14, &ground);
        let speed = asked.min(Running::fastest(0.0).value());
        let step = Running::at(MetersPerSecond::new(speed));
        let flies = step.aerial.value() / step.time().value();
        eprintln!("asked {asked}: {r:.2?}, in the air {flies:.2} of a step");
        assert!(person.is_running() && (r.mean.x / speed - 1.0).abs() < 0.05 && r.at.z.abs() < 0.5, "{asked}: {r:?}");
        assert!((r.push[0] - 1.0).abs() < 0.03 && (r.flight - flies).abs() < 0.08, "{asked}: {r:?}");
        assert!(r.lowest > 0.8 && r.tipped < 0.8, "{asked}: {r:?}");
    }
}

/// At 4 m/s they turn a right angle and run on that way, then stop within 12 m and stand.
#[test]
fn turns_a_corner_and_stops() {
    let (mut world, mut person, ground) = on_a_track(0.0);
    let _ = run(&mut world, &mut person, (DVec3::X, 4.0), 7, &ground);
    let turned = run(&mut world, &mut person, (DVec3::Z, 4.0), 7, &ground);
    let stopped = run(&mut world, &mut person, (DVec3::Z, 0.0), 6, &ground);
    let way = stopped.at.z - turned.at.z;
    eprintln!("turned {turned:.2?}; stopped in {way:.1} m {stopped:.2?}");
    assert!((turned.mean.z - 4.0).abs() < 0.2 && turned.mean.x.abs() < 0.2, "{turned:?}");
    assert!(person.is_standing() && stopped.v.length() < 0.05 && way < 12.0 && stopped.lowest > 0.8, "{stopped:?}");
}

/// Told to stop and to look another way at one moment, in the middle of a turn or on the straight, at four places in their stride,
/// they stop, stand and turn to it. With a run's own last step to stop them, one in six fell (§1265).
#[test]
fn stops_looking_another_way() {
    for (k, speed, angle) in [(0, 4.3, 90.0), (7, 4.3, 21.0), (5, 3.5, -90.0), (3, 2.5, 170.0)] {
        let (mut world, mut person, ground) = on_a_track(0.0);
        let _ = run(&mut world, &mut person, (DVec3::X, speed), 5, &ground);
        let to = DQuat::from_rotation_y(-f64::to_radians(angle)) * DVec3::X;
        for _ in 0..22 * k {
            let posture = person.running_posture(&world, to, MetersPerSecond::new(speed), &ground);
            person.hold(&mut world, &posture);
            world.step();
        }
        let r = run(&mut world, &mut person, (to, 0.0), 11, &ground);
        eprintln!("{speed} {angle}: {r:.2?}");
        assert!(person.is_standing() && r.lowest > 0.8 && r.v.length() < 0.05, "{speed} {angle}: {r:?}");
        assert!(person.facing().dot(to) > 0.97, "{speed} {angle}: faces {:?}", person.facing());
    }
}

/// Up a tenth, asked 3.8 m/s, they run at what the climb leaves of their fastest (Minetti's cost: 4.5 · 3.6 / 5.97 = 2.7 m/s);
/// down 15 % at 3 m/s.
#[test]
fn runs_up_and_down_a_hill() {
    for (grade, asked, speed) in [(0.1, 3.8, 2.7), (-0.15, 3.0, 3.0)] {
        let (mut world, mut person, ground) = on_a_track(grade);
        let r = run(&mut world, &mut person, (DVec3::X, asked), 12, &ground);
        eprintln!("{grade}: {r:.2?}, fastest {:.2}", Running::fastest(grade).value());
        assert!(person.is_running() && (r.mean.x / speed - 1.0).abs() < 0.12 && r.lowest > 0.7, "{grade}: {r:?}");
    }
}

/// Running at 3 m/s and shoved at the chest with `push`, N·s, `late` steps after 6 s, told to stop then if it `falls` them; how they ran on
/// for the next 4 s, or 12, and how high their head is at the end over the track.
fn shoved(push: DVec3, late: u32, falls: bool) -> (Ran, bool, f64) {
    let (mut world, mut person, ground) = on_a_track(0.0);
    let _ = run(&mut world, &mut person, (DVec3::X, 3.0), 6, &ground);
    for n in 0..late + 24 {
        let posture = person.running_posture(&world, DVec3::X, MetersPerSecond::new(3.0), &ground);
        person.hold(&mut world, &posture);
        let chest = person.body(Segment::Torso).unwrap();
        if n >= late {
            world.apply_force(chest, push * 10.0, world.pose(chest).unwrap().position);
        }
        world.step();
    }
    let (speed, seconds) = if falls { (0.0, 12) } else { (3.0, 4) };
    let r = run(&mut world, &mut person, (DVec3::X, speed), seconds, &ground);
    eprintln!("{push} after {late}: {r:.2?}");
    let head = world.pose(person.body(Segment::HeadNeck).unwrap()).unwrap().position.y;
    (r, person.is_running(), head)
}

/// Shoved at the chest with 40 N·s from behind, ahead or the side while running at 3 m/s, they run on. With 150 N·s from the
/// side they fall, and get up again: of 48 such shoves 30 stand within 12 s, whichever way the solver rounds (§1387); of these four two may
/// take longer.
#[test]
fn runs_on_after_a_shove() {
    for push in [DVec3::X * 40.0, DVec3::X * -40.0, DVec3::Z * 40.0] {
        let (r, runs, head) = shoved(push, 0, false);
        assert!(r.lowest > 0.6 && runs && head > 1.2, "{push}: {r:?}");
    }
    let up = [(150.0, 0), (-150.0, 0), (150.0, 40), (-150.0, 40)].map(|(push, late)| {
        let (r, runs, head) = shoved(DVec3::Z * push, late, true);
        assert!(r.lowest < 0.6 && !runs, "{push}: {r:?}");
        head > 1.2
    });
    assert!(up.iter().filter(|up| **up).count() >= 2, "{up:?}");
}

/// Toward a stair (17 cm risers, 28 cm treads) that begins at `from` at `speed`, they slow, stop short of it, go on up it walking, and run on from its top:
/// whether they did.
fn runs_up_to_a_stair(from: f64, speed: f64) -> bool {
    let (mut world, mut person, level) = on_a_track(0.0);
    let base = level(0.0, 0.0);
    let steps = 6;
    for k in 0..steps {
        let top = 0.17 * f64::from(k + 1);
        let x0 = from + 0.28 * f64::from(k);
        let size = DVec3::new(60.0 - x0, top, 4.0);
        let at = Pose::at(DVec3::new(x0 + 0.5 * size.x, base + 0.5 * top, 0.0));
        world
            .add_body(&BodyDesc::fixed(Shape::cuboid(size), Material { friction: 0.7, ..Material::CONCRETE }, at))
            .unwrap();
    }
    let ground =
        |x: f64, _: f64| base + (0..steps).filter(|k| x >= from + 0.28 * f64::from(*k)).map(|_| 0.17).sum::<f64>();
    let r = run(&mut world, &mut person, (DVec3::X, speed), 23, &ground);
    eprintln!("{from} m at {speed} m/s: {r:.2?}");
    r.at.x > from + 4.0 && person.is_running() && r.lowest > 0.7 && r.at.y - base > 0.17 * f64::from(steps) + 0.7
}

#[test]
fn walks_up_a_stair_it_comes_to() {
    assert!(runs_up_to_a_stair(20.0, 3.0));
}

/// From elsewhere and at other speeds: too near its first step as they stopped, they fell (§1226). Of 64 such runs 55 to 58 end running on
/// from the top, whichever way the solver rounds (§1387); of these four one may not.
#[test]
fn walks_up_a_stair_from_elsewhere() {
    let up = [(20.1, 3.2), (20.0, 2.8), (19.9, 3.1), (20.2, 2.9)].map(|(from, speed)| runs_up_to_a_stair(from, speed));
    assert!(up.iter().filter(|up| **up).count() >= 3, "{up:?}");
}

/// A jump asked for on the run comes with the next footfall: they fly further to the other foot than a stride, and run on.
#[test]
fn leaps_out_of_a_run() {
    for speed in [2.5, 3.5, 4.2] {
        let (mut world, mut person, ground) = on_a_track(0.0);
        run(&mut world, &mut person, (DVec3::X, speed), 5, &ground);
        person.jump(MetersPerSecond::new(1.5), MetersPerSecond::ZERO);
        let feet = [Segment::FootLeft, Segment::FootRight];
        let (mut falls, mut off): (Vec<f64>, bool) = (Vec::new(), true);
        for _ in 0..480 {
            let posture = person.running_posture(&world, DVec3::X, MetersPerSecond::new(speed), &ground);
            person.hold(&mut world, &posture);
            world.step();
            let down = feet.iter().find(|f| person.ground_under(&world, **f).is_some());
            if let (Some(f), true) = (down, off) {
                falls.push(world.pose(person.body(*f).unwrap()).unwrap().position.x);
            }
            off = down.is_none();
        }
        let strides: Vec<f64> = falls.windows(2).map(|w| w[1] - w[0]).collect();
        let (leap, after) = (strides[0].max(strides[1]), strides[strides.len() - 2..].iter().sum::<f64>() / 2.0);
        assert!(leap > 1.1 * after, "at {speed} m/s: {strides:?}");
        assert!(person.is_running() && !person.is_jumping(), "at {speed} m/s");
        assert!((person.centre_of_mass(&world).1.x / speed - 1.0).abs() < 0.1);
    }
}
