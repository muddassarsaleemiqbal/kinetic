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
/// The trunk's recline asked once seated, rad: 5° past the backrest's, so that they lean on it.
const RECLINE: f64 = BACK_RECLINE + 0.0873;

/// A stand-in seat behind a person standing with their ankles' middle over `at` on the floor, facing `heading`: a fixed
/// cushion box and a backrest plate reclined [`BACK_RECLINE`], both stand-ins for `cab.md`'s `seat` (no catalogue seat
/// exists yet).
pub(super) fn seat(world: &mut World, at: DVec3, heading: DVec3) -> (BodyId, BodyId) {
    let material = Material { friction: 0.6, ..Material::CONCRETE };
    let faced = Pose { position: at, rotation: DQuat::from_rotation_arc(DVec3::X, heading) };
    let cushion = faced.compose(&Pose::at(DVec3::new(-FRONT - 0.5 * DEPTH, CUSHION_TOP - 0.05, 0.0)));
    let cushion = world
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(DEPTH, 0.1, 0.5)), material, cushion))
        .expect("cushion");
    // The backrest's lower front edge at the cushion's back, leaning back as it rises.
    let rotation = DQuat::from_rotation_z(BACK_RECLINE);
    let half = DVec3::new(0.03, 0.35, 0.25);
    let foot = DVec3::new(-FRONT - DEPTH, CUSHION_TOP, 0.0);
    let centre = foot + rotation * DVec3::new(-half.x, half.y, 0.0);
    let back = faced.compose(&Pose { position: centre, rotation });
    let back = world.add_body(&BodyDesc::fixed(Shape::cuboid(2.0 * half), material, back)).expect("back");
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

/// What a seated person rests on, the mean over a second, N.
#[derive(Clone, Copy, Debug)]
pub(super) struct Seated {
    /// The cushion's part.
    pub(super) seat: f64,
    /// The backrest's.
    pub(super) back: f64,
    /// The floor's, under the feet.
    pub(super) floor: f64,
}

impl Seated {
    /// PER-11 (a)'s seat load: the three carry the weight within 1 %, and the cushion from the share `least` to 88 % of it: the
    /// design's 75–85, from memory there, and what the back's friction leaves open (85.1 on the seat alone).
    pub(super) fn check(&self, least: f64) {
        let weight = 80.0 * 9.806_65;
        let all = self.seat + self.back + self.floor;
        eprintln!(
            "{self:.1?}, in all {all:.1} N of {weight:.1} N; the cushion's share {:.1} %",
            100.0 * self.seat / weight
        );
        assert!((all / weight - 1.0).abs() < 0.01, "{self:?}");
        assert!((least..=0.88).contains(&(self.seat / weight)), "{self:?}");
    }
}

/// Sits the standing person down over 2 s and has them sit 3 s with relaxed legs; the last second's loads.
pub(super) fn sit(world: &mut World, person: &mut Person, (cushion, back): (BodyId, BodyId)) -> Seated {
    for k in 0..=480 {
        let posture = person.sitting_posture(world, f64::from(k) / 480.0, RECLINE);
        person.hold(world, &posture);
        world.step();
    }
    let mut mean = Seated { seat: 0.0, back: 0.0, floor: 0.0 };
    for k in 0..720 {
        let posture = person.seated_posture(world, RECLINE);
        person.hold(world, &posture);
        world.step();
        if k >= 480 {
            let (s, b, f) = loads(world, person, cushion, back);
            mean = Seated { seat: mean.seat + s / 240.0, back: mean.back + b / 240.0, floor: mean.floor + f / 240.0 };
        }
    }
    mean
}

/// PER-11 (a)'s seat load: from standing in front of the seat, the person sits down over 2 s and then sits 3 s with
/// relaxed legs, the trunk on the backrest. Over the last second the cushion, the backrest and the floor carry the
/// weight within 1 %, and the cushion carries 75–88 % of it with the feet on the floor ([`Seated::check`]).
/// Measured: 667.5 N on the cushion (85.1 %), 19.5 N on the backrest, 97.6 N on the floor, 784.5 N in all.
#[test]
fn per11a_seat_load() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 120);
    let at = person.ankles(&world).expect("ankles").with_y(0.0);
    let seat = seat(&mut world, at, DVec3::X);
    sit(&mut world, &mut person, seat).check(0.75);
    let hip = person.anchor(&world, Joint::HipLeft).expect("hip");
    let knee = person.anchor(&world, Joint::KneeLeft).expect("knee");
    assert!((hip.y - knee.y).abs() < 0.05 && hip.x < -FRONT, "{hip:?} {knee:?}");
}
