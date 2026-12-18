use kn_math::DVec3;
use kn_person_body::Segment;

use super::{stand, standing_on};

/// The largest distance any segment has moved from `start`.
fn moved(world: &kn_physics::World, person: &crate::Person, start: &[DVec3]) -> f64 {
    Segment::ALL
        .iter()
        .zip(start)
        .map(|(s, p0)| {
            person.body(*s).and_then(|b| world.pose(b)).map_or(f64::INFINITY, |p| (p.position - *p0).length())
        })
        .fold(0.0, f64::max)
}

fn positions(world: &kn_physics::World, person: &crate::Person) -> Vec<DVec3> {
    Segment::ALL
        .iter()
        .map(|s| person.body(*s).and_then(|b| world.pose(b)).map_or(DVec3::ZERO, |p| p.position))
        .collect()
}

/// The largest distance any segment strays from where it spawned over the first second standing, and the positions
/// at its end.
fn first_second(world: &mut kn_physics::World, person: &mut crate::Person) -> (f64, Vec<DVec3>) {
    let start = positions(world, person);
    let mut most = 0.0f64;
    for _ in 0..240 {
        stand(world, person, 1);
        most = most.max(moved(world, person, &start));
    }
    (most, positions(world, person))
}

/// PER-04 (a), level: spawned standing, no segment moves 1 mm at any time in the first second, and none creeps 1 mm
/// over the 9 s after.
#[test]
fn per04a_level() {
    let (mut world, mut person) = standing_on(DVec3::Y);
    let (one, at_one) = first_second(&mut world, &mut person);
    stand(&mut world, &mut person, 2160);
    let creep = moved(&world, &person, &at_one);
    eprintln!("level: {one} in 1 s, {creep} creep");
    assert!(one < 1e-3, "{one}");
    assert!(creep < 1e-3, "{creep}");
}

/// PER-04 (a), a 20° slope of dry concrete (μ 0.70): the same.
#[test]
fn per04a_slope() {
    let a = 20f64.to_radians();
    let normal = DVec3::new(-a.sin(), a.cos(), 0.0);
    let (mut world, mut person) = standing_on(normal);
    let (one, at_one) = first_second(&mut world, &mut person);
    stand(&mut world, &mut person, 2160);
    let creep = moved(&world, &person, &at_one);
    eprintln!("slope: {one} in 1 s, {creep} creep");
    assert!(one < 1e-3, "{one}");
    assert!(creep < 1e-3, "{creep}");
}
