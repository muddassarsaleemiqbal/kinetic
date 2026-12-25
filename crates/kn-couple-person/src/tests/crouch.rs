//! Crouching in the world (`docs/decisions.md` §1266).

use kn_math::DVec3;
use kn_person_balance::fall::State;
use kn_person_body::Segment;
use kn_physics::World;
use kn_units::{Meters, MetersPerSecond};

use super::{stand, standing_on, standing_on_a_plain};
use crate::crouch::LOWEST;

/// `person-physiology-camera.md` §5: the eyes come from 1.64 m down to 1.02 m. They crouch there still, on the same spot, and
/// stand up again as tall as they were.
#[test]
fn crouches_down_and_stands_up_again() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let head = person.body(Segment::HeadNeck).unwrap();
    let tall = world.pose(head).unwrap().position.y;
    for (asked, down) in [(LOWEST, 1.64 - 1.02), (Meters::ZERO, 0.0)] {
        person.crouch(asked);
        for _ in 0..240 * 3 {
            let posture = person.balance_posture(&world, DVec3::X);
            person.hold(&mut world, &posture);
            world.step();
        }
        let (at, v) = (world.pose(head).unwrap().position.y, person.centre_of_mass(&world).1);
        assert!((tall - at - down).abs() < 0.03, "down {} for {down}", tall - at);
        assert!(v.length() < 0.03, "{v:?}");
        assert_eq!((person.steps_taken(), person.fall_state()), (0, State::Standing));
    }
}

/// What a crouched walk came to.
#[derive(Debug, Default)]
struct Crept {
    /// Its speed along the heading, m/s, and how far under standing the head was, least and most, m.
    speed: f64,
    down: [f64; 2],
    fell: bool,
}

/// Walks along +x over `ground` by `asked(t)`: the speed and how low, m/s and m; its speed and head read from 4 s to 7 s of 12.
fn creep(grade: f64, asked: impl Fn(f64) -> [f64; 2]) -> Crept {
    let normal = DVec3::new(-grade, 1.0, 0.0).normalize();
    let (mut world, mut person) = standing_on_a_plain(normal);
    let foot = person.ankles(&world).unwrap() - normal * person.sole_plan().ankle.value();
    let ground = move |x: f64, _: f64| foot.y + grade * (x - foot.x);
    stand(&mut world, &mut person, 240);
    let head = person.body(Segment::HeadNeck).unwrap();
    let over = |world: &World, x: f64| world.pose(head).unwrap().position.y - ground(x, 0.0);
    let tall = over(&world, person.centre_of_mass(&world).0.x);
    let mut out = Crept { down: [f64::INFINITY, 0.0], ..Crept::default() };
    for k in 0..240 * 12 {
        let t = f64::from(k) / 240.0;
        let [speed, low] = asked(t);
        person.crouch(Meters::new(low));
        let posture = person.walking_posture(&world, DVec3::X, MetersPerSecond::new(speed), &ground);
        person.hold(&mut world, &posture);
        world.step();
        let (c, v) = person.centre_of_mass(&world);
        if (4.0..7.0).contains(&t) {
            let down = tall - over(&world, c.x);
            out.down = [out.down[0].min(down), out.down[1].max(down)];
            out.speed += v.x / 720.0;
        }
        out.fell |= person.fall_state() != State::Standing;
    }
    out
}

/// Crouched they walk at the speed asked with the head level, and come up to stop, whenever in a step that is asked.
#[test]
fn walks_crouched_and_stops() {
    for (speed, stop, grade) in [(0.5, 7.0, 0.0), (0.8, 7.1, -0.05), (0.9, 7.4, 0.0)] {
        let c = creep(grade, |t| [if t > 1.0 && t < stop { speed } else { 0.0 }, 0.34]);
        assert!(!c.fell && (c.speed / speed - 1.0).abs() < 0.1, "{speed}: {c:?}");
        assert!(c.down[0] > 0.18 && c.down[1] < 0.3 && c.down[1] - c.down[0] < 0.06, "{speed}: {c:?}");
    }
}

/// They go down and come up as they walk, on the level and down a ramp of 5 %; up it they walk on upright.
#[test]
fn crouches_as_they_walk() {
    for grade in [0.0, 0.05, -0.05] {
        let c =
            creep(grade, |t| [if t > 0.5 && t < 9.5 { 0.8 } else { 0.0 }, if t > 2.0 && t < 7.0 { 0.34 } else { 0.0 }]);
        assert!(!c.fell && if grade > 0.0 { c.down[1] < 0.12 } else { c.down[0] > 0.17 }, "{grade}: {c:?}");
    }
}

/// They go down at any moment of a step: eight across two steps, walking at 1 m/s.
#[test]
fn goes_down_at_any_moment() {
    for k in 0..8 {
        let from = 2.0 + 0.14 * f64::from(k);
        let c = creep(0.0, |t| [if t > 0.5 { 1.0 } else { 0.0 }, if t > from { 0.34 } else { 0.0 }]);
        assert!(!c.fell && c.down[1] > 0.18, "{from}: {c:?}");
    }
}

/// Bent they turn a right angle, come up, and turn another: they stay up, and go where they were asked.
#[test]
fn turns_bent_and_after() {
    for k in 0..4 {
        let (mut world, mut person) = standing_on_a_plain(DVec3::Y);
        let foot = person.ankles(&world).unwrap().y - person.sole_plan().ankle.value();
        let up = 8.0 + 0.3 * f64::from(k);
        for n in 0..240 * 18 {
            let t = f64::from(n) / 240.0;
            person.crouch(Meters::new(if t > 1.5 && t < up { 0.34 } else { 0.0 }));
            let toward = if t > 3.5 && t < up + 0.5 {
                DVec3::Z
            } else if t > 7.0 {
                DVec3::NEG_X
            } else {
                DVec3::X
            };
            let speed = MetersPerSecond::new(if t < 0.5 { 0.0 } else { 0.8 });
            let posture = person.walking_posture(&world, toward, speed, &|_, _| foot);
            person.hold(&mut world, &posture);
            world.step();
            assert!(person.fall_state() == State::Standing, "{up}: at {t:.1} s");
        }
        let (c, v) = person.centre_of_mass(&world);
        assert!(v.x < -0.5 && c.z > 1.0, "{up}: {c:?} {v:?}");
    }
}

/// One who walks bent low under a beam, comes up past it and stops to turn round stays on their feet, wherever in their stride they
/// stop (§1501): leaning over a foot that had just come down, and arched back though the foot behind them bore, each of these fell.
#[test]
fn stops_and_turns_round_past_a_beam() {
    for farther in [0.0, 0.054, 0.108] {
        assert_eq!(past_a_beam(Meters::new(3.4 + farther)), None, "{farther} m farther");
    }
}

/// When one who goes under a beam and turns round `past` it falls, if they do, s.
fn past_a_beam(past: Meters) -> Option<f64> {
    let (mut world, mut person) = standing_on_a_plain(DVec3::Y);
    let foot = person.ankles(&world).unwrap().y - person.sole_plan().ankle.value();
    let beam = person.centre_of_mass(&world).0 + DVec3::X * 3.0;
    let mut way = 1.0;
    for k in 0..240 * 16_u32 {
        let c = (person.centre_of_mass(&world).0 - beam).with_y(0.0);
        if c.x > past.value() {
            way = -1.0;
        }
        let on = way * c.x;
        person.crouch(Meters::new(if on > -2.6 && on < 0.7 { 0.34 } else { 0.0 }));
        let heading = DVec3::new(way * 1.5, 0.0, -c.z).normalize_or(DVec3::X);
        let faces = person.heading().dot(heading) > 0.8;
        let speed = MetersPerSecond::new(if k < 240 || !faces { 0.0 } else { 0.8 });
        let posture = person.walking_posture(&world, heading, speed, &|_, _| foot);
        person.hold(&mut world, &posture);
        world.step();
        if person.centre_of_mass(&world).0.y < 0.6 {
            return Some(f64::from(k) / 240.0);
        }
    }
    None
}
