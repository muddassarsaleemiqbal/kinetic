//! A block on ice, pushed.

use kn_physics::{BodyDesc, Material, Settings, Shape};
use kn_units::KilogramsPerSquareMeterSecond;

use super::*;

const G: f64 = 9.806_65;

fn kelvin(t: f64) -> Kelvin {
    Kelvin::new(t).unwrap()
}

/// 1,400 kg of car on a floor without friction, 60 kg of dry snow on its roof of 2 m².
fn car(world: &mut World) -> Laden {
    let bare = Material { friction: 0.0, ..Material::CONCRETE };
    let floor = Pose::at(DVec3::Y * -0.5);
    world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(400.0, 1.0, 20.0)), bare, floor)).unwrap();
    let size = DVec3::new(4.0, 1.0, 2.0);
    let made = Material { density: KilogramsPerCubicMeter::new(1_400.0 / 8.0), friction: 0.0, ..Material::CONCRETE };
    let body = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), made, Pose::at(DVec3::Y * 0.5))).unwrap();
    let pad = Pad { centre: DVec3::Y * 0.5, turn: DQuat::IDENTITY, size: [Meters::new(1.6), Meters::new(1.25)] };
    let mut laden = Laden::new(body, pad);
    laden.snow.fall(KilogramsPerSquareMeterSecond::new(30.0), kelvin(265.15), Seconds::new(1.0));
    laden
}

/// Pushed with `force` for `time`: the car's speed, and what came off with when.
fn push(world: &mut World, laden: &mut Laden, force: f64, time: f64) -> (f64, Option<(f64, Shed)>) {
    let h = world.settings().step.value();
    let mut t = 0.0;
    while t < time {
        let pose = world.pose(laden.body).unwrap();
        world.apply_force(laden.body, DVec3::X * force, pose.position);
        if let Some(shed) = laden.ride(world) {
            return (world.velocity(laden.body).unwrap().0.x, Some((t, shed)));
        }
        world.step();
        t += h;
    }
    (world.velocity(laden.body).unwrap().0.x, None)
}

/// 0.404 g is 3.96 m/s². At 3 m/s² of the two together the snow stays, and the car gains what 1,460 kg gain.
#[test]
fn it_rides_along_while_its_friction_holds_it() {
    let mut world = World::new(Settings::default());
    let mut laden = car(&mut world);
    let (speed, shed) = push(&mut world, &mut laden, 1_460.0 * 3.0, 1.0);
    println!("{speed} m/s, {:?}", laden.slid());
    assert!(shed.is_none() && laden.slid().length() < 1e-9 && (speed - 3.0).abs() < 0.03);
}

/// At 8,760 N it slides: the snow gains 3.96 m/s² and the car (8,760 − 60 × 3.96) / 1,400 = 6.09, and 0.8 m of roof are gone from under it in √(1.6 / 2.13) = 0.867 s. All that
/// was pushed in is in the two of them.
#[test]
fn it_slides_off_a_car_that_brakes_hard() {
    let mut world = World::new(Settings::default());
    let mut laden = car(&mut world);
    let force = 1_460.0 * 6.0;
    let (speed, shed) = push(&mut world, &mut laden, force, 3.0);
    let (time, shed) = shed.unwrap();
    println!("{time:.3} s, the car {speed:.3} m/s, {shed:?}");
    assert!((time - 0.867).abs() < 0.02);
    assert!((speed - 6.09 * time).abs() < 0.05 && (shed.velocity.x - 0.404 * G * time).abs() < 0.05);
    let momentum = 1_400.0 * speed + shed.mass.value() * shed.velocity.x;
    assert!((momentum / (force * time) - 1.0).abs() < 0.01, "{momentum}");
    assert!((shed.mass.value() - 60.0).abs() < 1e-9 && world.body_payload(laden.body).is_none());
}

/// Frozen on, it stays at three times that. At 90 km/h, `u* = 1.50 m/s` over the 0.35 at which it starts, fresh snow goes at 0.68 × 1.3 / 9.81 × 0.35 / 1.50 × (1.50² − 0.35²) = 0.045 kg/s
/// a metre of width: 3.4 kg in a minute. Wet snow stays.
#[test]
fn frozen_it_stays_and_loose_it_blows_away() {
    let mut world = World::new(Settings::default());
    let mut laden = car(&mut world);
    laden.snow.frozen = true;
    let (_, shed) = push(&mut world, &mut laden, 1_460.0 * 18.0, 1.0);
    assert!(shed.is_none() && laden.slid().length() < 1e-9);
    let air = (MetersPerSecond::new(25.0), KilogramsPerCubicMeter::new(1.3));
    let mut wet = laden;
    wet.snow.pack.temperature = kelvin(FREEZING);
    for _ in 0..60 {
        laden.blows(air.0, kelvin(265.15), air.1, Seconds::new(1.0));
        wet.blows(air.0, kelvin(273.15), air.1, Seconds::new(1.0));
    }
    println!("{:?} and {:?} are left", laden.mass(), wet.mass());
    assert!((60.0 - laden.mass().value() - 3.4).abs() < 0.1 && (wet.mass().value() - 60.0).abs() < 1e-9);
}
