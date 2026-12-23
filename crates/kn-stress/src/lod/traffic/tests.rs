//! LOD-16: cars back from the statistical world.

use kn_lod_systems::{Puff, Ring, Rubbed, StatAgent, StatWorld, Stranded};
use kn_math::DVec3;
use kn_units::{
    Coulombs, Joules, Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, Radians, Seconds,
};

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
            rubbed: Rubbed::default(),
            puff: Puff::default(),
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

/// A car towing 3 kN at 20 m/s wears its treads near as it does far: near, its tyres' own sliding work, by the depth it takes
/// off them; far, `F² / C` a metre, `F` what they pull with. Near, the brush slides a little more than its stiffness alone would
/// have it, `F / 3 μ N` more: a tenth. And a car set down after a year's work, 60 MJ of it, comes
/// on treads as thin as that work makes them.
#[test]
fn a_far_car_wears_its_treads_as_a_near_one_does() {
    let car = settled(4_000.0);
    let kind = car.archetype().unwrap();
    let standing = car.standing().unwrap();
    let road = Hills(Ring::new(Meters::new(1_000.0), &[Meters::new(0.0); 20]).unwrap());
    let mut car = standing.at(&road, Meters::new(5_000.0), MetersPerSecond::new(20.0)).unwrap();
    car.wear(Joules::new(0.0));
    let radius = car.vehicle.wheels[0].radius.value();
    let resist = kind.rolling * kind.mass.value() * 9.806_65;
    let (mut from, mut new, mut pulled) = (0.0, 0.0, 0.0);
    for step in 0..14 * SECOND {
        if step == 4 * SECOND {
            (from, new) = (car.motion().0.position.x, car.tread().unwrap().value());
        }
        let v = car.motion().1.x;
        let pull = 3_000.0 + resist + 4_000.0 * (20.0 - v);
        let at = car.motion().0.position;
        car.world.apply_force(car.frame, DVec3::X * -3_000.0, at);
        assert!(car.step(&road, pull * radius / 4.0));
        pulled += pull / (14.0 * 240.0);
    }
    let run = car.motion().0.position.x - from;
    let lost = new - car.tread().unwrap().value();
    // What work takes as much off four such treads.
    let mut worn = standing.car().unwrap();
    worn.wear(Joules::new(6e7));
    let a_joule = (new - worn.tread().unwrap().value()) / 6e7;
    let near = lost / a_joule / run;
    let [driven, _] = kind.slip.unwrap();
    let far = 3_000.0 * 3_000.0 / driven.value();
    println!("{near:.2} J a metre near, {far:.2} far, pulling {pulled:.0} N; a year takes {:.2} mm", a_joule * 6e10);
    assert!((1.0..1.12).contains(&(near / far)), "{near} J a metre near, {far} far");
    assert!((0.5e-3..5e-3).contains(&(a_joule * 6e7)));
}

/// The pickup's own shape gives it an ordinary pickup's drag area ahead, `C_D A` of 1.0 to 1.5 m² (a drag coefficient of 0.4 to 0.55 on 2.6 m²), and in a wind from its bow's quarter more.
#[test]
fn a_pickups_shape_drags_as_pickups_do() {
    let polar = super::polar().unwrap();
    let area = |yaw: f64| {
        let (s, c) = yaw.to_radians().sin_cos();
        let air = DVec3::new(-20.0 * c, 0.0, -20.0 * s);
        -polar.loads(air, KilogramsPerCubicMeter::new(1.225)).0.x / (0.5 * 1.225 * 400.0)
    };
    let all: Vec<f64> = [0.0, 10.0, 20.0, 30.0, 60.0, 90.0, 180.0].map(area).to_vec();
    println!("{all:.3?} m²");
    assert!((1.0..1.5).contains(&all[0]) && all[2] > all[0] && all[6] < 0.0, "{all:?}");
}
