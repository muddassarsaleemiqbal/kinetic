//! LOD-16: cars back from the statistical world.

use kn_lod_systems::{Ring, StatAgent, StatWorld, Stranded};
use kn_math::DVec3;
use kn_units::{Coulombs, Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, Radians, Seconds};

use super::Hills;
use crate::lod::car::tests::{SECOND, settled};

/// A 20 km ring of hills 4 m high a kilometre long.
fn hills() -> Ring {
    let height = |k: u32| Meters::new(4.0 * (core::f64::consts::TAU * f64::from(k) / 100.0).sin());
    Ring::new(Meters::new(10.0), &(0..2_000).map(height).collect::<Vec<_>>()).unwrap()
}

/// A thousand cars in four lanes on it, half a minute's worth of each other's company apart.
fn traffic(kind: kn_lod_systems::Archetype) -> StatWorld {
    let mut world =
        StatWorld::new(hills(), vec![kind], KilogramsPerCubicMeter::new(1.225), Kelvin::new(288.15).unwrap());
    for id in 0..1_000_u32 {
        let (lane, place) = (id % 4, id / 4);
        let agent = StatAgent {
            id,
            archetype: 0,
            lane,
            at: Meters::new(80.0 * f64::from(place) + 20.0 * f64::from(lane)),
            speed: MetersPerSecond::new(22.0),
            fuel: Kilograms::new(40.0),
            charge: Coulombs::from_amp_hours(60.0),
            engine: Kelvin::new(350.0).unwrap(),
            odometer: Meters::new(0.0),
            hours: Seconds::new(0.0),
            wheel: Radians::new(0.0),
            gear: 0,
            breach: kn_lod_systems::Breach::default(),
            flooded: kn_units::CubicMeters::new(0.0),
            stranded: Stranded::No,
            last: 0,
        };
        world.add(agent).unwrap();
    }
    world
}

/// The least room between two cars of a lane, m.
fn least_room(world: &StatWorld) -> f64 {
    let span = world.ring().length().value();
    let mut least = f64::INFINITY;
    for lane in 0..4 {
        let mut at: Vec<f64> = world.agents().iter().filter(|a| a.lane == lane).map(|a| a.at.value()).collect();
        at.sort_by(f64::total_cmp);
        let next = at.iter().skip(1).copied().chain([at[0] + span]);
        least = at.iter().zip(next).map(|(a, b)| b - a - 5.5).fold(least, f64::min);
    }
    least
}

/// LOD-16: a thousand cars driven ten minutes over hills as statistical vehicles, then twenty of them set down as
/// whole cars at the statistical world's place and speed, reduced for three seconds and whole for three, each driven by
/// its own driver and engine map among the others.
#[test]
fn lod_16_cars_come_back_from_the_statistical_world() {
    let car = settled(4_000.0);
    let kind = car.archetype().unwrap();
    let standing = car.standing().unwrap();
    let mut world = traffic(kind);
    let road = Hills(hills());
    let mut now = 0;
    while now < 600 * 240 {
        now += 1;
        world.tick(now);
    }
    let mut far = world.clone();
    let mut near = Vec::new();
    for k in (0..1_000).step_by(50) {
        let a = world.bring_near(k, now).unwrap();
        let mut car = standing.at(&road, a.at, a.speed).unwrap();
        car.reduce().unwrap();
        near.push((k, a, car));
    }
    let (mut dropped, mut jumped) = (0.0_f64, 0.0_f64);
    for step in 0..6 * SECOND {
        now += 1;
        world.tick(now);
        far.tick(now);
        for (k, start, car) in &mut near {
            if step == 3 * SECOND {
                car.restore().unwrap();
            }
            let drawn = world.drive(*k, now).unwrap();
            let (pose, v, _) = car.motion();
            let way = v.normalize_or(DVec3::X);
            car.world.apply_force(car.frame, way * -drawn.drag.value(), pose.position);
            assert!(car.step(&road, drawn.torque.value() / 4.0), "car {k} at step {step}");
            let (after, v, _) = car.motion();
            world.follow(*k, Meters::new(after.position.x - pose.position.x), MetersPerSecond::new(v.length()));
            if step == 0 {
                jumped = jumped.max((v.length() - start.speed.value()).abs());
            }
            if step < SECOND / 2 {
                dropped = dropped.max(standing.lift(car, &road).abs());
            }
        }
    }
    let (mut burnt, mut apart) = ([0.0; 2], 0.0_f64);
    for (k, start, _) in &near {
        let (a, b) = (world.agents()[*k], far.bring_near(*k, now).unwrap());
        burnt[0] += start.fuel.value() - a.fuel.value();
        burnt[1] += start.fuel.value() - b.fuel.value();
        apart = apart.max((a.speed.value() - b.speed.value()).abs());
    }
    assert!(dropped < 2e-3, "a car moved {dropped} m on its springs as it came");
    assert!(jumped < 0.05, "a car's speed jumped {jumped} m/s");
    assert!(apart < 0.05, "near and far {apart} m/s apart after six seconds");
    assert!((burnt[0] / burnt[1] - 1.0).abs() < 0.015, "burnt {burnt:?} kg");
    assert!(least_room(&world) > 0.0, "two cars overlap");
}
