//! AW1's boats on calm water and in the storm.

use kn_couple_air_water::Swell;
use kn_hydro::Planing;
use kn_math::{DVec3, det};
use kn_units::{Kilograms, Meters, MetersPerSecond, Radians, Seconds};

use super::super::boat::water;
use super::{Boat, Class, Fleet, Scene, Sea};

/// `class` on calm water told to come 0.5 rad round, after a minute: its speed and trim, and itself.
fn underway(class: Class) -> (f64, f64, Boat) {
    let mut scene = Scene::new(None);
    let mut boat = Boat::launch(scene.world_mut(), class, DVec3::ZERO, 0.0, false).unwrap();
    boat.heading = 0.5;
    for _ in 0..60 * 240 {
        let _ = boat.load(scene.world_mut(), &|_| Meters::new(0.0), Swell::CALM, Seconds::new(1.0 / 240.0));
        let _ = scene.step();
    }
    let pose = scene.world().pose(boat.body()).unwrap();
    let ahead = pose.rotation * DVec3::X;
    let speed = scene.world().velocity(boat.body()).unwrap().0.dot(ahead);
    let course = det::atan2(ahead.z, ahead.x);
    println!("{class:?}: {speed:.2} m/s, trim {:.4}, course {course:.4}, {:?} rad/s", ahead.y, boat.drives[0].speed());
    assert!((course - 0.5).abs() < 0.01, "{class:?} on {course}");
    (speed, det::asin(ahead.y), boat)
}

/// A workboat's two diesels put it on the plane, at the trim Savitsky's equations give its weight, balance and speed; the trawler's keeps it
/// under its hull's speed, `1.34 sqrt(L)` knots with `L` in feet, 6.1 m/s. Both come round to their course and hold it.
#[test]
fn a_workboat_planes_and_a_trawler_does_not() {
    let (speed, trim, boat) = underway(Class::Workboat);
    let hull = Planing { beam: Meters::new(3.2), deadrise: Radians::new(0.261_799_39) };
    let (mass, balance) = (Kilograms::new(8_000.0), Meters::new(4.2));
    let steady = kn_hydro::planing::equilibrium(&hull, mass, balance, MetersPerSecond::new(speed), &water()).unwrap();
    println!("Savitsky {steady:?}, {:?}", boat.hull.on_plane());
    assert!(boat.drives.len() == 2 && boat.hull.on_plane().0 > 0.99 && speed > 7.0, "{speed} m/s");
    assert!((trim / steady.trim.value() - 1.0).abs() < 0.2, "{trim} against {steady:?}");
    let (speed, _, boat) = underway(Class::Trawler);
    assert!(boat.drives.len() == 1 && speed > 3.0 && speed < 6.1, "{speed} m/s");
}

/// Ten of them for four seconds in the storm: some panel strikes hard, the screws come out of the water, and nothing goes wrong.
#[test]
fn ten_ride_the_storm() {
    let mut scene = Scene::new(Some(Sea::storm()));
    let fleet = Fleet::launch(scene.world_mut(), 10, DVec3::ZERO);
    let bodies: Vec<_> = fleet.boats().iter().map(Boat::body).collect();
    scene.add(Box::new(fleet));
    let (mut fastest, mut steepest) = (0.0_f64, 0.0_f64);
    for _ in 0..4 * 240 {
        let _ = scene.step();
        for &b in &bodies {
            let (pose, (v, _)) = (scene.world().pose(b).unwrap(), scene.world().velocity(b).unwrap());
            fastest = fastest.max(v.length());
            steepest = steepest.max(1.0 - (pose.rotation * DVec3::Y).y);
        }
    }
    println!("fastest {fastest} m/s, furthest over {steepest}");
    assert!(scene.world().faults() == 0 && fastest < 15.0 && steepest < 0.5, "{fastest} m/s, {steepest}");
}
