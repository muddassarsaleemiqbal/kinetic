//! Fires that spread.

use kn_fire::{Fuel, Stuff};
use kn_storage::cell::Chemistry;
use kn_storage::lithium::cell;
use kn_storage::pack::Thermal;
use kn_units::{Amps, Joules, JoulesPerKelvin, SquareMeters, WattsPerKelvin};

use super::*;

const DT: Seconds = Seconds::new(1.0 / 60.0);

fn tyre(at: DVec3) -> Burning {
    let t = Kelvin::STANDARD_AMBIENT;
    Burning::new(at, Solid::new(Stuff::RUBBER, Kilograms::new(40.0), SquareMeters::new(2.5), t))
}

/// Diesel runs out between a truck's wheels at 15 g/s and is lit. In a wind of 4 m/s the tyre 1.5 m downwind is alight
/// within three minutes and the one as far upwind is not after ten; in still air neither is as soon.
#[test]
fn a_leak_lights_the_tyre_downwind() {
    let run = |wind: f64| {
        let mut b = Blaze { wind: DVec3::X * wind, ..Blaze::default() };
        let mut puddle = Puddle::new(DVec3::ZERO, Spill::new(Fuel::DIESEL, None));
        puddle.leak = KilogramsPerSecond::new(0.015);
        b.puddles.push(puddle);
        b.things = [1.5, -1.5].map(|x| tyre(DVec3::new(x, 0.5, 0.0))).to_vec();
        for _ in 0..60 * 5 {
            b.step(&mut [], DT);
        }
        assert!(b.offer(Source::Lightning, DVec3::ZERO, 0.0));
        let mut lit = [f64::INFINITY; 2];
        for k in 0..60 * 600 {
            b.step(&mut [], DT);
            for (lit, t) in lit.iter_mut().zip(&b.things) {
                if t.solid.burns() {
                    *lit = lit.min(f64::from(k) / 60.0);
                }
            }
        }
        (lit, b)
    };
    let ([down, up], b) = run(4.0);
    let ([still, _], _) = run(0.0);
    assert!(down < 180.0 && up.is_infinite() && still > down, "{down} {up} {still}");
    assert!(b.heat().value() > 1e6);
}

/// Petrol burning in one puddle lights the next half a metre off by its vapour; diesel's does not. Foam over a puddle puts
/// it out for as long as it lies.
#[test]
fn petrol_carries_a_flame_and_foam_stops_it() {
    let run = |fuel: Fuel, foam: f64| {
        let mut b = Blaze::default();
        let lying = |x: f64| {
            let hollow = Some(SquareMeters::new(1.0));
            Puddle::new(DVec3::X * x, Spill::lying(fuel, Kilograms::new(20.0), hollow))
        };
        b.puddles = vec![lying(0.0), lying(1.7)];
        assert!(b.offer(Source::Lightning, DVec3::X * -0.4, 0.0));
        b.puddles[1].foam = foam;
        for _ in 0..60 * 30 {
            b.step(&mut [], DT);
        }
        b.puddles.iter().map(|p| p.burning).collect::<Vec<_>>()
    };
    assert_eq!(run(Fuel::PETROL, 0.0), [true, true]);
    assert_eq!(run(Fuel::DIESEL, 0.0), [true, false]);
    assert_eq!(run(Fuel::PETROL, 1.0), [true, false]);
    let mut b = Blaze::default();
    b.puddles.push(Puddle::new(DVec3::ZERO, Spill::lying(Fuel::DIESEL, Kilograms::new(5.0), None)));
    let spark = Source::Spark { energy: Joules::new(0.1), fuel: Kelvin::STANDARD_AMBIENT };
    assert!(!b.offer(spark, DVec3::ZERO, 0.0), "cold diesel does not light from a spark");
}

fn pack() -> Pack {
    let thermal = Thermal {
        heat_capacity: JoulesPerKelvin::new(900.0),
        adjacent: WattsPerKelvin::new(1.0),
        cooling: WattsPerKelvin::new(0.5),
        coolant: Kelvin::STANDARD_AMBIENT,
    };
    Pack::new(cell(Chemistry::Nmc, 50.0), 12, thermal)
}

/// A sound pack of 2.5 kWh over a burning pool runs away inside a minute or two, every cell of it, and burns with it: its
/// cells give their 47 kJ/Wh over what the pool gives. Untouched by any fire it does nothing.
#[test]
fn a_pack_over_a_fire_runs_away_and_burns() {
    let run = |lit: bool| {
        let mut b = Blaze::default();
        let hollow = Some(SquareMeters::new(0.6));
        b.puddles.push(Puddle::new(DVec3::ZERO, Spill::lying(Fuel::DIESEL, Kilograms::new(20.0), hollow)));
        b.packs.push(PackFire::new(DVec3::Y * 0.8, 0.8, 0.3));
        if lit {
            b.offer(Source::Lightning, DVec3::ZERO, 0.0);
        }
        let mut packs = [pack()];
        let (mut first, mut total, mut peak) = (f64::INFINITY, 0.0, 0.0_f64);
        for k in 0..60 * 1_200 {
            packs[0].advance(Amps::ZERO, DT);
            b.step(&mut packs, DT);
            if b.packs[0].gone() > 0 {
                first = first.min(f64::from(k) / 60.0);
            }
            let own = b.heats[1];
            total += own * DT.value();
            peak = peak.max(own);
        }
        (first, total, peak, b)
    };
    let (first, total, peak, b) = run(true);
    let hours = 12.0 * 50.0 * pack().spec().ocv.full();
    assert!((30.0..240.0).contains(&first) && b.packs[0].gone() == 12, "{first}");
    assert!((total / (47e3 * hours) - 1.0).abs() < 0.05 && peak > 200.0 * hours, "{total} {peak}");
    let (never, none, _, _) = run(false);
    assert!(never.is_infinite() && none <= 0.0);
}

fn hose(at: DVec3, wide: f64, rate: f64, fog: bool) -> Option<Hosed> {
    Some(Hosed { at: (at, wide), water: Water { rate: KilogramsPerSquareMeterSecond::new(rate), fog } })
}

/// A battery lead chafed through sparks as it touches the frame and lets go: 480 A in some 4 µH is half a joule. That lights petrol under it and
/// leaves diesel alone, unless the day, or the engine over it, has it past 55 °C.
#[test]
fn a_chafed_lead_lights_petrol_and_not_diesel() {
    let lights = |fuel: Fuel, celsius: f64| {
        let mut b = Blaze::default();
        b.puddles.push(Puddle::new(DVec3::ZERO, Spill::lying(fuel, Kilograms::new(5.0), None)));
        let warm = Kelvin::from_celsius(celsius).unwrap();
        b.offer(parting(Amps::new(480.0), Henries::new(4e-6), warm), DVec3::X * 0.3, 0.2)
    };
    assert!(lights(Fuel::PETROL, 20.0) && !lights(Fuel::DIESEL, 20.0) && lights(Fuel::DIESEL, 60.0));
    let Source::Spark { energy, .. } = parting(Amps::new(480.0), Henries::new(4e-6), Kelvin::STANDARD_AMBIENT) else {
        panic!("a spark")
    };
    assert!((energy.value() - 0.46).abs() < 0.01);
}

/// Fog of 12 L/min on a square metre puts burning diesel out and takes two fifths off petrol. A jet puts out neither: it goes under them, and they
/// burn over some three times the ground.
#[test]
fn water_puts_out_what_it_can_cool() {
    let after = |fuel: Fuel, water: Option<Hosed>| {
        let mut b = Blaze::default();
        let mut puddle = Puddle::new(DVec3::ZERO, Spill::new(fuel, None));
        puddle.leak = KilogramsPerSecond::new(0.05);
        b.puddles.push(puddle);
        (0..60 * 5).for_each(|_| b.step(&mut [], DT));
        assert!(b.offer(Source::Lightning, DVec3::ZERO, 0.0));
        (0..60 * 60).for_each(|_| b.step(&mut [], DT));
        let before = b.heat().value();
        b.hosed = water;
        (0..60 * 10).for_each(|_| b.step(&mut [], DT));
        (b.puddles[0].burning, b.heat().value() / before, b.puddles[0].spill.area().value())
    };
    let (fog, jet) = (hose(DVec3::ZERO, 3.0, 0.2, true), hose(DVec3::ZERO, 3.0, 0.3, false));
    let [none, misted, played] = [None, fog, jet].map(|w| [Fuel::DIESEL, Fuel::PETROL].map(|f| after(f, w)));
    println!("none {none:.2?}\nfog {misted:.2?}\njet {played:.2?}");
    assert!(!misted[0].0 && misted[1].0 && played.iter().all(|p| p.0));
    assert!((0.5..0.9).contains(&misted[1].1), "{misted:?}");
    assert!(played[0].2 > 1.25 * none[0].2 && played[0].1 > 1.2, "{played:?}");
}

/// A burning tyre is out at once under a hose, and stays out: its face is cold. Over a burning puddle a trickle does not do it. And a pack that
/// is kept wet over a fire does not run away.
#[test]
fn water_cools_what_it_falls_on() {
    let mut b = Blaze::default();
    b.puddles
        .push(Puddle::new(DVec3::ZERO, Spill::lying(Fuel::DIESEL, Kilograms::new(3.0), Some(SquareMeters::new(0.5)))));
    b.things.push(tyre(DVec3::Y * 0.5));
    assert!(b.offer(Source::Lightning, DVec3::ZERO, 0.0));
    while !b.things[0].solid.burns() {
        b.step(&mut [], DT);
    }
    b.hosed = hose(DVec3::Y * 0.5, 1.0, 0.003, false);
    (0..60 * 5).for_each(|_| b.step(&mut [], DT));
    assert!(b.things[0].solid.burns(), "a trickle put it out");
    b.hosed = hose(DVec3::Y * 0.5, 1.0, 0.3, true);
    (0..60 * 5).for_each(|_| b.step(&mut [], DT));
    assert!(!b.things[0].solid.burns() && b.things[0].solid.surface().to_celsius() < 60.0);
    b.hosed = None;
    (0..60 * 60).for_each(|_| b.step(&mut [], DT));
    assert!(!b.things[0].solid.burns());

    let mut b = Blaze::default();
    let hollow = Some(SquareMeters::new(0.6));
    b.puddles.push(Puddle::new(DVec3::ZERO, Spill::lying(Fuel::PETROL, Kilograms::new(20.0), hollow)));
    b.packs.push(PackFire::new(DVec3::Y * 0.8, 0.8, 0.3));
    b.offer(Source::Lightning, DVec3::ZERO, 0.0);
    b.hosed = hose(DVec3::ZERO, 1.0, 0.2, true);
    let mut packs = [pack()];
    for _ in 0..60 * 400 {
        packs[0].advance(Amps::ZERO, DT);
        b.step(&mut packs, DT);
    }
    assert!(b.packs[0].gone() == 0 && b.puddles[0].spill.mass.value() < 20.0);
}
