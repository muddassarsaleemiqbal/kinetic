//! PER-13 (a) in the world: carrying a 25 kg crate in both hands.

use kn_math::{DQuat, DVec3};
use kn_person_body::Segment;
use kn_person_body::skeleton::Side;
use kn_person_interact::carry::{Carry, foot_load};
use kn_person_interact::reach::Grip;
use kn_physics::{BodyDesc, MassProperties, Material, Pose, Shape, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Radians};

use super::{stand, standing_on};
use crate::Person;

/// The feet's vertical load from the ground, N.
fn feet(world: &World, person: &Person) -> f64 {
    let mut touches = Vec::new();
    let mut sum = 0.0;
    for foot in [Segment::FootLeft, Segment::FootRight] {
        world.touches(person.body(foot).expect("foot"), &mut touches);
        sum += touches.iter().map(|t| t.force.y).sum::<f64>();
    }
    sum
}

/// PER-13 (a): the standing person takes a 25 kg crate in both hands off a stand and holds it: the feet's load rises
/// by its weight, 245.2 N, within 1 %; the crate is a two-hand carry, and a 60 kg one is refused.
#[test]
fn per13a_crate_in_both_hands() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let centre = DVec3::new(0.40, 1.0, 0.0);
    let size = DVec3::new(0.3, 0.3, 0.4);
    let material = Material { friction: 0.6, ..Material::WOOD };
    // 25 kg, the inertia of a solid box of its size.
    let m = 25.0;
    let box_inertia = |a: f64, b: f64| KilogramMetersSquared::new(m * (a * a + b * b) / 12.0);
    let mass = MassProperties {
        mass: Kilograms::new(m),
        inertia: [box_inertia(size.y, size.z), box_inertia(size.x, size.z), box_inertia(size.x, size.y)],
        volume: CubicMeters::new(size.x * size.y * size.z),
    };
    let crate_ = world
        .add_body(&BodyDesc::dynamic(Shape::cuboid(size), material, Pose::at(centre)).with_mass(mass))
        .expect("crate");
    world.set_group(crate_, 1);
    let stand_at = centre - DVec3::Y * (0.5 * size.y + 0.05);
    let table = world
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(0.3, 0.1, 0.4)), material, Pose::at(stand_at)))
        .expect("stand");
    let hand = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    let grips = [Side::Left, Side::Right].map(|s| {
        let z = if s == Side::Left { -0.5 } else { 0.5 } * size.z;
        (s, Grip { point: centre + DVec3::new(0.0, 0.0, z), hand })
    });
    let step = |world: &mut World, person: &mut Person, held: &[Option<crate::hands::Grasp>; 2]| {
        let mut posture = person.standing_posture(world, DVec3::X);
        for (side, grip) in &grips {
            let _ = person.reach_posture(world, *side, grip, Radians::new(0.3), &mut posture);
        }
        posture.hands = held.map(|g| g.and_then(|g| g.load(world, 0.5 * foot_load(Kilograms::new(25.0)).value())));
        person.hold(world, &posture);
        world.step();
    };
    let mut before = 0.0;
    for k in 0..360 {
        step(&mut world, &mut person, &[None; 2]);
        if k >= 240 {
            before += feet(&world, &person) / 120.0;
        }
    }
    let held =
        grips.map(|(side, grip)| Some(person.grasp(&mut world, side, crate_, grip.point, [550.0; 3]).expect("grasp")));
    person.carry(Some((crate_, Kilograms::new(m))));
    for _ in 0..24 {
        step(&mut world, &mut person, &held);
    }
    assert!(world.remove_body(table));
    let mut after = 0.0;
    for k in 0..480 {
        step(&mut world, &mut person, &held);
        if k >= 240 {
            after += feet(&world, &person) / 240.0;
        }
    }
    let rise = after - before;
    let want = foot_load(Kilograms::new(25.0)).value();
    let held = world.pose(crate_).expect("crate").position;
    eprintln!(
        "feet {before:.1} N, holding {after:.1} N: up {rise:.1} N of {want:.1} N; the crate at {held:.3?}, steps {}",
        person.steps_taken()
    );
    assert!((rise / want - 1.0).abs() < 0.01, "{rise}");
    assert_eq!(Carry::of(Kilograms::new(25.0)), Carry::TwoHand);
    assert!(matches!(Carry::of(Kilograms::new(60.0)), Carry::Refused { .. }));
}

/// Walks at 1.0 m/s for `long` s with `m` kg in both hands (none for nothing) as a worker with a crate does, and stops: the pelvis's lowest height until 4 s after.
fn stops_with(m: f64, long: f64) -> f64 {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let size = DVec3::new(0.3, 0.3, 0.4);
    let grips = |world: &World, person: &Person| {
        let pelvis = person.pelvis(world).expect("pelvis");
        let centre = DVec3::new(pelvis.x + 0.4, 1.0, pelvis.z);
        let hand = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        [Side::Left, Side::Right].map(|s| {
            let z = if s == Side::Left { -0.5 } else { 0.5 } * size.z;
            (s, Grip { point: centre + DVec3::new(0.0, 0.0, z), hand })
        })
    };
    let mut held = [None; 2];
    if m > 0.0 {
        let to = grips(&world, &person);
        let centre = 0.5 * (to[0].1.point + to[1].1.point);
        let i = |a: f64, b: f64| KilogramMetersSquared::new(m * (a * a + b * b) / 12.0);
        let mass = MassProperties {
            mass: Kilograms::new(m),
            inertia: [i(size.y, size.z), i(size.x, size.z), i(size.x, size.y)],
            volume: CubicMeters::new(size.x * size.y * size.z),
        };
        let desc = BodyDesc::dynamic(Shape::cuboid(size), Material::WOOD, Pose::at(centre)).with_mass(mass);
        let crate_ = world.add_body(&desc).expect("crate");
        world.set_group(crate_, 1);
        held = to.map(|(s, g)| Some(person.grasp(&mut world, s, crate_, g.point, [550.0; 3]).expect("grasp")));
        person.carry(Some((crate_, Kilograms::new(m))));
    }
    let own = kn_units::MetersPerSecond::new(1.0);
    let pace = Carry::of(Kilograms::new(m)).speed(own).value();
    let mut lowest = f64::INFINITY;
    for k in 0..u32::MAX {
        let t = f64::from(k) / 240.0;
        if t > long + 5.0 {
            break;
        }
        let v = if t > 1.0 && t < long + 1.0 { pace } else { 0.0 };
        let mut posture = if t < 1.0 {
            person.balance_posture(&world, DVec3::X)
        } else {
            person.walking_posture(&world, DVec3::X, kn_units::MetersPerSecond::new(v), &|_, _| 0.0)
        };
        if m > 0.0 {
            for (side, grip) in &grips(&world, &person) {
                let _ = person.reach_posture(&world, *side, grip, Radians::new(0.3), &mut posture);
            }
            let share = 0.5 * foot_load(Kilograms::new(m)).value();
            posture.hands = held.map(|g| g.and_then(|g: crate::hands::Grasp| g.load(&world, share)));
        }
        person.hold(&mut world, &posture);
        world.step();
        lowest = lowest.min(person.pelvis(&world).expect("pelvis").y);
    }
    lowest
}

/// Told to stop at any moment of a step, with nothing or with 5, 12 or 35 kg in both hands, they do, on their feet: where the step that lands cannot stop them they take one more. Half of those with 5 and 12 kg went down before.
#[test]
fn stops_with_a_load() {
    for (m, longs) in [(0.0, [4.52, 4.0]), (5.0, [4.26, 4.65]), (12.0, [4.39, 4.65]), (35.0, [4.39, 4.52])] {
        let lowest = longs.map(|long| stops_with(m, long));
        println!("{m} kg: {lowest:.2?} m");
        assert!(lowest.iter().all(|y| *y > 0.8), "{m} kg: {lowest:?}");
    }
}
