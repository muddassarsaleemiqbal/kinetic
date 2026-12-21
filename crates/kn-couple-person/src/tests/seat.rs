//! PER-11 (a)'s seat load in the world: the person sits down onto a seat and sits with relaxed legs
//! (`docs/decisions.md` §449).

use kn_math::{DQuat, DVec3};
use kn_person_body::{Joint, Segment};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};

use super::{stand, standing_on};
use crate::rig::Person;

/// The cushion's top over the floor, m: the knee's height less the thigh's radius, so level thighs rest on it.
const CUSHION_TOP: f64 = 0.42;
/// The cushion's front edge behind the ankles, m.
const FRONT: f64 = 0.12;
/// The cushion's depth, m.
const DEPTH: f64 = 0.45;
/// The backrest's recline from vertical, rad (10°).
const BACK_RECLINE: f64 = 0.1745;
/// The trunk's recline asked once seated, rad: the backrest's.
const RECLINE: f64 = 0.1745;

/// A stand-in seat behind the standing person (facing +x): a fixed cushion box and a backrest plate reclined
/// [`BACK_RECLINE`], both stand-ins for `cab.md`'s `seat` (no catalogue seat exists yet).
fn seat(world: &mut World, floor: f64) -> (BodyId, BodyId) {
    let material = Material { friction: 0.6, ..Material::CONCRETE };
    let top = floor + CUSHION_TOP;
    let cushion = DVec3::new(-FRONT - 0.5 * DEPTH, top - 0.05, 0.0);
    let cushion = world
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(DEPTH, 0.1, 0.5)), material, Pose::at(cushion)))
        .expect("cushion");
    // The backrest's lower front edge at the cushion's back, leaning back as it rises.
    let rotation = DQuat::from_rotation_z(BACK_RECLINE);
    let half = DVec3::new(0.03, 0.35, 0.25);
    let foot = DVec3::new(-FRONT - DEPTH, top, 0.0);
    let centre = foot + rotation * DVec3::new(-half.x, half.y, 0.0);
    let back = world
        .add_body(&BodyDesc::fixed(Shape::cuboid(2.0 * half), material, Pose { position: centre, rotation }))
        .expect("back");
    (cushion, back)
}

/// The vertical pushes on the person's bodies from the cushion, the backrest and anything else (the floor), N.
fn loads(world: &World, person: &Person, cushion: BodyId, back: BodyId) -> (f64, f64, f64) {
    let (mut seat, mut rest, mut floor) = (0.0, 0.0, 0.0);
    let mut touches = Vec::new();
    for s in Segment::ALL {
        touches.clear();
        world.touches(person.body(s).expect("body"), &mut touches);
        for t in &touches {
            if t.other == cushion {
                seat += t.force.y;
            } else if t.other == back {
                rest += t.force.y;
            } else if !Segment::ALL.iter().any(|q| person.body(*q) == Some(t.other)) {
                floor += t.force.y;
            }
        }
    }
    (seat, rest, floor)
}

/// PER-11 (a)'s seat load: from standing in front of the seat, the person sits down over 2 s and then sits 3 s with
/// relaxed legs, the trunk on the backrest. Over the last second the cushion, the backrest and the floor carry the
/// weight within 1 %, and the cushion carries 75–85 % of it with the feet on the floor (the design's band, from
/// memory there). Measured: 611.1 N on the cushion (77.9 %), 87.5 N on the backrest, 85.9 N on the floor, 784.5 N
/// in all; the hips 0.49 m over the floor, the knees' 0.50.
#[test]
fn per11a_seat_load() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 120);
    let (cushion, back) = seat(&mut world, 0.0);
    let n = 480;
    for k in 0..=n {
        let posture = person.sitting_posture(&world, f64::from(k) / f64::from(n), RECLINE);
        person.hold(&mut world, &posture);
        world.step();
    }
    let mut sums = Vec::new();
    for k in 0..720 {
        let posture = person.seated_posture(&world, RECLINE);
        person.hold(&mut world, &posture);
        world.step();
        if k >= 480 {
            sums.push(loads(&world, &person, cushion, back));
        }
    }
    let count = f64::from(u32::try_from(sums.len()).expect("count"));
    let (s, b, f) = sums.iter().fold((0.0, 0.0, 0.0), |a, x| (a.0 + x.0 / count, a.1 + x.1 / count, a.2 + x.2 / count));
    let weight = 80.0 * 9.806_65;
    let hip = person.anchor(&world, Joint::HipLeft).expect("hip");
    let knee = person.anchor(&world, Joint::KneeLeft).expect("knee");
    eprintln!(
        "over the last 1 s: cushion {s:.1} N, backrest {b:.1} N, floor {f:.1} N, in all {:.1} N of {weight:.1} N; the \
         cushion's share {:.1} %; hips at {:.2} m, knees at {:.2} m",
        s + b + f,
        100.0 * s / weight,
        hip.y,
        knee.y
    );
    assert!(((s + b + f) / weight - 1.0).abs() < 0.01);
    assert!((0.75..=0.85).contains(&(s / weight)), "{}", s / weight);
    assert!((hip.y - knee.y).abs() < 0.05 && hip.x < -FRONT, "{hip:?} {knee:?}");
}
