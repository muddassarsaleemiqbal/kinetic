//! Out of deep water over its edge (`docs/decisions.md` §963).

use core::f64::consts::PI;

use kn_math::{DQuat, DVec3};
use kn_person_balance::fall::State;
use kn_person_balance::water::FRESH_WATER;
use kn_person_body::{Build, Layout, Segment};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::MetersPerSecond;

use crate::Person;
use crate::mantle::{Edge, HIGHEST_OUT, Refusal};
use crate::water::Water;

const DEEP: f64 = 3.0;

/// Water with a deck `over` m above it from x = 0 on, and a swimmer `far` m before that, turned by `yaw` from facing it.
fn quay(over: f64, far: f64, yaw: f64) -> (World, Person, Edge) {
    let mut world = World::new(Settings::default());
    let material = Material { friction: 0.7, ..Material::CONCRETE };
    let bed = Shape::cuboid(DVec3::new(30.0, 1.0, 20.0));
    world.add_body(&BodyDesc::fixed(bed, material, Pose::at(DVec3::Y * (-DEEP - 0.5)))).expect("bed");
    let deck = Shape::cuboid(DVec3::new(10.0, DEEP + over, 20.0));
    let middle = DVec3::new(5.0, 0.5 * (over - DEEP), 0.0);
    world.add_body(&BodyDesc::fixed(deck, material, Pose::at(middle))).expect("deck");
    let turned = Pose { position: DVec3::ZERO, rotation: DQuat::from_rotation_y(yaw) };
    let person = Person::spawn(&mut world, Layout::standing(Build::REFERENCE), turned, DVec3::Y, 1).expect("spawn");
    let pelvis = person.body(Segment::Pelvis).expect("pelvis");
    let rotation = world.pose(pelvis).expect("pose").rotation;
    let at = Pose { position: DVec3::new(-far, -0.45, 0.0), rotation };
    world.teleport(pelvis, at, DVec3::ZERO, DVec3::ZERO).expect("let in");
    (world, person, Edge { at: DVec3::Y * over, over: DVec3::X, bears: None })
}

/// Swims on, or hauls out where that has begun.
fn go(world: &mut World, person: &mut Person, busy: bool) {
    let posture = if busy {
        person.balance_posture(world, DVec3::X)
    } else {
        person.walking_posture(world, DVec3::X, MetersPerSecond::new(1.0), &|_: f64, _: f64| -DEEP)
    };
    person.hold(world, &posture);
    person.wet(world, &Water { level: 0.0, density: FRESH_WATER, current: DVec3::ZERO, jacket: 0.0 });
    world.step();
}

/// When a swimmer from there stands on the deck, s; none if they don't within `seconds`.
fn out_by(over: f64, far: f64, yaw: f64, seconds: u32) -> Option<f64> {
    let (mut world, mut person, edge) = quay(over, far, yaw);
    let mut stood = 0;
    (0..seconds * 240).map(|n| f64::from(n) / 240.0).find(|_| {
        let there = person.centre_of_mass(&world).0.x > 0.0;
        let busy =
            there || person.is_hauling_out() || person.is_climbing_over() || person.haul_out(&world, &edge).is_ok();
        go(&mut world, &mut person, busy);
        let up = person.centre_of_mass(&world).0.y > over + 0.8 && person.fall_state() == State::Standing;
        stood = if up { stood + 1 } else { 0 };
        stood > 480
    })
}

/// From open water a swimmer comes to the edge, takes hold of it, hauls themselves out and stands up on the deck.
#[test]
fn hauls_out_over_the_edge() {
    let tries = [(0.06, 2.5, 0.0), (0.12, 2.5, 0.1), (0.12, 3.0, -0.15), (0.24, 2.5, 0.0)];
    let out = tries.map(|(over, far, yaw)| {
        let by = out_by(over, far, yaw, 75);
        eprintln!("{over} m over the water, from {far} m, turned {yaw}: out by {by:?}");
        by.is_some()
    });
    assert!(out.iter().filter(|o| **o).count() >= 3, "{out:?}");
}

/// Nobody hauls out from too far off, over too high an edge or from dry land; and an edge let go of holds no one.
#[test]
fn when_it_cannot_be_done() {
    let (mut world, mut person, edge) = quay(0.12, 2.5, 0.0);
    assert_eq!(person.haul_out(&world, &edge), Err(Refusal::NotSwimming), "before the water is felt");
    for _ in 0..480 {
        go(&mut world, &mut person, false);
    }
    assert_eq!(person.haul_out(&world, &edge), Err(Refusal::NotBefore));
    let high = Edge { at: DVec3::Y * (HIGHEST_OUT.value() + 0.3), ..edge };
    assert!(matches!(person.haul_out(&world, &high), Err(Refusal::TooHigh(by)) if (by.value() - 0.3).abs() < 1e-9));
    assert!(!person.is_hauling_out());
}

/// One who has fallen into deep water swims off.
#[test]
fn swims_off_after_a_fall() {
    let (mut world, mut person, _) = quay(0.12, 6.0, 0.0);
    person.fall.goes_down();
    let from = person.centre_of_mass(&world).0.x;
    for _ in 0..20 * 240 {
        go(&mut world, &mut person, false);
    }
    let on = person.centre_of_mass(&world).0.x - from;
    assert!(on > 1.0 && person.is_swimming(), "{on} m on");
}

/// One who lies on the back beside an edge rolls over away from it, whichever way the head lies.
#[test]
fn rolls_away_from_an_edge() {
    for yaw in [0.5, -0.5] {
        let (mut world, person, _) = quay(0.12, 2.5, 0.0);
        let pelvis = person.body(Segment::Pelvis).expect("pelvis");
        let upright = world.pose(pelvis).expect("pose").rotation;
        let turn = DQuat::from_rotation_y(yaw * PI) * DQuat::from_rotation_z(0.5 * PI);
        let at = Pose { position: DVec3::new(0.5, 0.3, 0.0), rotation: turn * upright };
        world.teleport(pelvis, at, DVec3::ZERO, DVec3::ZERO).expect("laid");
        assert!(person.facing_up(&world) > 0.9, "on the back");
        let goes = person.lying_frame(&world).1 * person.rolls_to(&world);
        assert!(goes.x > 0.9, "{goes} with the edge toward -x");
    }
}
