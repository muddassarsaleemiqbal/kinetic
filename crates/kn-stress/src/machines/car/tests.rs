//! One car, three boxes: away from rest, up a hill, at a steady speed, and parked.

use super::*;

fn car(gearing: Gearing) -> CarRig {
    let mut c = CarRig::new(gearing).unwrap();
    c.run(1.0);
    c
}

/// Floored from rest: the time to 100 km/h, and the least push on the car from 30 to 100 as a share of the mean.
fn sprint(gearing: Gearing) -> (f64, f64, CarRig) {
    let mut c = car(gearing);
    c.shift(Lever::Drive);
    c.run(0.5);
    let start = c.reading().time;
    c.accelerate(1.0);
    let (mut least, mut sum, mut n) = (f64::MAX, 0.0, 0.0);
    while c.reading().road < 100.0 && c.reading().time < start + 40.0 {
        c.run(0.1);
        let r = c.reading();
        if (r.time * 2.0).fract() < 0.2 {
            println!(
                "{:4.1} s {:5.1} km/h {:4.0} rpm, gear {:?} {:.2}{}{}, {:5.0} N, tyres {:+.2}",
                r.time - start,
                r.road,
                r.rpm.0,
                r.gear,
                r.ratio,
                if r.changing { " changing" } else { "" },
                if r.locked { " locked" } else { "" },
                r.push,
                r.spin
            );
        }
        if r.road > 30.0 {
            (least, sum, n) = (least.min(r.push), sum + r.push, n + 1.0);
        }
    }
    (c.reading().time - start, least * n / sum, c)
}

/// 1,450 kg with 100 kW make 100 km/h in some nine to thirteen seconds with any of the three; the twin clutch, with no converter and no
/// drag of open packs, is not the slowest, and none of them ever stops pushing on the way.
#[test]
fn all_three_reach_a_hundred_without_a_gap() {
    let times: Vec<f64> = Gearing::ALL
        .into_iter()
        .map(|g| {
            let (time, least, c) = sprint(g);
            println!("{}: {time:.1} s, least push {least:.2} of the mean, {:.0} g", g.name(), c.reading().fuel);
            assert!((7.5..14.0).contains(&time), "{g:?}: {time} s");
            assert!(least > 0.2, "{g:?}: {least}");
            time
        })
        .collect();
    assert!(times[1] < times[0].max(times[2]), "{times:?}");
}

/// Steady at some 90 km/h each is in its longest gear, the two with converters locked up, the engine well under 3,000 rpm.
#[test]
fn at_a_steady_ninety_they_are_in_top() {
    for g in Gearing::ALL {
        let mut c = car(g);
        c.shift(Lever::Drive);
        for _ in 0..600 {
            let r = c.reading();
            c.accelerate((0.03 * (90.0 - r.road) + 0.12).clamp(0.0, 0.7));
            c.run(0.1);
        }
        let r = c.reading();
        println!("{}: {r:.3?}", g.name());
        assert!((r.road - 90.0).abs() < 5.0 && r.rpm.0 < 2_800.0 && r.ratio < 0.8, "{g:?}: {r:?}");
        assert_eq!(r.locked, g != Gearing::Twin, "{g:?}");
    }
}

/// In drive with the foot off, the converters creep on the flat and the twin clutch stands. In park the pawl holds the car on
/// 20 %; the twin clutch has none, and rolls.
#[test]
fn converters_creep_and_a_pawl_holds() {
    for g in Gearing::ALL {
        let mut c = car(g);
        c.shift(Lever::Drive);
        c.run(5.0);
        let creeps = c.reading().road;
        let mut c = car(g);
        c.slope(0.20);
        c.run(5.0);
        let r = c.reading();
        println!("{}: creeps at {creeps:.1} km/h; parked on 20 %: {:.2} km/h", g.name(), r.road);
        if g == Gearing::Twin {
            assert!(creeps.abs() < 0.1 && r.road < -10.0);
        } else {
            assert!((2.0..12.0).contains(&creeps) && r.parked && r.road.abs() < 0.1, "{g:?}: {creeps}, {r:?}");
        }
    }
}

/// Its timing belt parts at speed: it pulls no more and slows down by itself, its valves bent. A new belt alone gives it nothing back.
#[test]
fn a_car_whose_timing_belt_parts_rolls_to_a_halt() {
    let mut c = car(Gearing::Automatic);
    c.shift(Lever::Drive);
    c.accelerate(0.5);
    c.run(12.0);
    let fast = c.reading();
    c.part_belt();
    c.run(5.0);
    let cut = c.reading();
    c.new_belt(false);
    c.run(5.0);
    let belted = c.reading();
    println!("{fast:?}\n{cut:?}\n{belted:?}");
    assert!(fast.road > 40.0 && cut.road < fast.road && cut.push < 0.0 && cut.timing == (true, true));
    assert!(belted.road < cut.road && belted.push < 0.2 * fast.push && belted.timing == (false, true));
}

/// At 100 km/h, 150 N on the pedal stop it at 0.8 g while its engine runs. Parked with the key off, the first push has all but the same help, each after it
/// less, and from the fourth the foot is alone; hold it there, start the engine, and the pedal sinks: a garage's own check of a booster.
#[test]
fn with_the_engine_off_the_pedal_goes_hard() {
    let mut c = car(Gearing::Twin);
    c.shift(Lever::Drive);
    c.accelerate(1.0);
    while c.reading().road < 100.0 {
        c.run(0.1);
    }
    c.accelerate(0.0);
    c.run(1.0);
    c.brake();
    c.run(0.5);
    let helped = c.reading();
    c.run(0.5);
    let stops = (helped.road - c.reading().road) / 3.6 / 0.5;
    println!("{helped:.3?}, {stops:.2} m/s²");
    assert!((7.0..9.5).contains(&stops), "{stops}");
    c.run(5.0);
    c.shift(Lever::Park);
    c.brake();
    c.run(2.0);
    c.turn_key();
    c.run(2.0);
    assert!(c.reading().rpm.0.abs() < 30.0, "{:?}", c.reading());
    let mut help = Vec::new();
    for _ in 0..5 {
        c.brake();
        c.run(0.4);
        help.push(c.reading().brakes.air);
        c.brake();
        c.run(0.4);
    }
    println!("{help:.0?} N");
    assert!(help[0] > 0.8 * helped.brakes.air && help[4] < 0.3 * help[0], "{help:?}");
    assert!(help.windows(2).all(|w| w[1] <= w[0]), "{help:?}");
    c.brake();
    c.run(0.4);
    c.turn_key();
    c.run(3.0);
    let r = c.reading();
    assert!(r.rpm.0 > 600.0 && r.brakes.air > 0.95 * helped.brakes.air, "{r:?}");
}

/// Its cab stands past 55 °C after its hour in the sun at 35. Driven at half throttle with its cooler on it is under 26 °C in ten minutes, for a load the engine
/// feels; with a stone through its condenser its charge goes in the next hour and it warms again.
#[test]
fn its_cooler_works_until_its_gas_is_gone() {
    let mut c = car(Gearing::Belt);
    let baked = c.reading().climate.within.air.to_celsius();
    c.shift(Lever::Drive);
    c.accelerate(0.3);
    c.run(60.0);
    c.cool();
    c.run(600.0);
    let cooled = c.reading().climate;
    println!("{baked} °C\n{cooled:.2?}");
    let cooler = cooled.cooler.unwrap();
    assert!(baked > 55.0 && cooled.within.air.to_celsius() < 26.0, "{baked} °C, then {cooled:?}");
    c.hole();
    c.run(1_800.0);
    let holed = c.reading().climate;
    println!("{holed:.2?}");
    let left = holed.cooler.unwrap();
    assert!(!left.engaged && left.charge < cooler.charge * 0.3, "{left:?}");
    assert!(holed.within.air.to_celsius() > cooled.within.air.to_celsius() + 10.0, "{holed:?}");
}
