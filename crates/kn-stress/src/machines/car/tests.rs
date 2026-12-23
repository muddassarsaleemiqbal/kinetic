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

/// 1,450 kg with 100 kW make 100 km/h in some nine to thirteen seconds with any of the three, and within a tenth of each other: a
/// converter multiplies away from rest what it slips away later, and a belt holds the engine at its best but loses more. None of them ever
/// stops pushing on the way.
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
    let (least, most) = times.iter().fold((f64::MAX, 0.0_f64), |(a, b), &t| (a.min(t), b.max(t)));
    assert!(most < 1.1 * least, "{times:?}");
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

/// Wet leads on two of its four: at idle, where little is squeezed, they still fire; floored they miss, and it pulls half as hard until they
/// have dried off its warm engine. Plugs worn to 1.8 mm ask half as much again, and a sound coil has it yet. A hose perished behind its throttle lets
/// in more than its computer may make up for: its idle goes out, falls, catches as the throttle opens after it, and goes out again; it pulls as before.
#[test]
fn wet_leads_worn_plugs_and_a_perished_hose() {
    let floored = |ready: fn(&mut CarRig)| {
        let mut c = car(Gearing::Automatic);
        ready(&mut c);
        c.run(5.0);
        let idling = c.reading();
        // How many of its idle's charges are too lean to light, and the least it turns at.
        let mut hunts = [0.0_f64, f64::INFINITY];
        for _ in 0..400 {
            c.run(0.01);
            let r = c.reading();
            hunts = [hunts[0] + f64::from(u8::from(r.misfires.lambda > 1.45)) / 400.0, hunts[1].min(r.rpm.0)];
        }
        c.shift(Lever::Drive);
        c.accelerate(1.0);
        c.run(8.0);
        let r = c.reading();
        println!("idle {hunts:.2?} {:.2?}\n  floored {:.0} km/h {:.2?}", idling.misfires, r.road, r.misfires);
        (idling, r, hunts)
    };
    let (idle, sound, steady) = floored(|_| ());
    assert!(idle.misfires.share < 1e-3 && sound.misfires.share < 1e-3 && (700.0..1_000.0).contains(&idle.rpm.0));
    let (idle, wet, _) = floored(|c| {
        c.puddle();
    });
    assert!(idle.misfires.share < 0.05 && (0.35..0.55).contains(&wet.misfires.share), "{wet:?}");
    assert!(wet.road < 0.8 * sound.road, "{} of {}", wet.road, sound.road);
    let (_, worn, _) = floored(|c| assert!(c.wear_plugs()));
    let asks = worn.misfires.spark[0] / sound.misfires.spark[0];
    assert!(worn.misfires.share < 0.02 && (1.3..1.8).contains(&asks), "{asks}");
    let (_, leaks, hunting) = floored(|c| assert!(c.perish()));
    assert!(steady[0] == 0.0 && (0.1..0.9).contains(&hunting[0]) && hunting[1] > 500.0, "{steady:?} {hunting:?}");
    assert!((leaks.road / sound.road - 1.0).abs() < 0.1, "{} of {}", leaks.road, sound.road);
}

/// Kept to 90 km/h on the pedal down 7.5 km of a pass of 16 %, its brakes make heat of what the hill gives it less what the air, the tyres and its
/// engine take, and its discs come to some 480 °C. Stopped at the bottom with no wind on them, the heat goes on into the fluid behind the
/// pistons: new, it does not boil and the pedal is where it was; three years old, it does: with the foot off, its steam pushes the
/// calipers' fluid back up to the reservoir, and the next time the pedal goes to the floor. Water
/// on the discs cracks them.
#[test]
fn old_brake_fluid_boils_at_the_foot_of_a_pass() {
    let mut c = car(Gearing::Automatic);
    c.shift(Lever::Drive);
    c.accelerate(1.0);
    while c.reading().road < 90.0 {
        c.run(0.1);
    }
    c.accelerate(0.0);
    c.slope(-0.16);
    assert!(c.keep());
    c.run(300.0);
    let r = c.reading();
    let hill = 0.16 * 1_450.0 * 9.806_65;
    println!("{:.0} km/h, {:.1?} of {hill:.0} N", r.road, r.brakes);
    assert!((r.road - 90.0).abs() < 2.0 && r.brakes.holds < 0.75 * hill && r.brakes.holds > 0.5 * hill, "{r:?}");
    assert!((420.0..520.0).contains(&r.brakes.discs[0]), "{:?}", r.brakes);
    c.slope(0.0);
    c.brake();
    c.run(6.0);
    c.shift(Lever::Park);
    let stood = c.reading().brakes;
    println!("{stood:.2?}");
    assert!(c.puddle() && c.reading().brakes.warp == 0.0, "{stood:?}");
    c.run(180.0);
    let soaked = c.reading().brakes;
    println!("{soaked:.2?}");
    assert!(
        c.reading().brakes.warp > 0.0 && soaked.fluid[0] > stood.fluid[0] + 20.0 && soaked.fluid[0] < soaked.fluid[1]
    );
    assert!(!soaked.pedal.1 && soaked.line > 60e5, "{soaked:?}");
    c.brake();
    c.run(1.0);
    assert!(c.change_fluid());
    c.run(4.0);
    c.brake();
    c.run(1.0);
    let steam = c.reading().brakes;
    println!("{steam:.2?}");
    assert!(steam.pedal.1 && steam.line < 5e5 && steam.holds < 0.1 * soaked.holds, "{steam:?}");
}

/// The bare pipe to its back in fifteen salted winters: `150 µm t^0.523` a side has 0.08 mm of its 0.7 left, and holds `2 σ t / d`, 136 bar. In twenty it is through, and
/// goes at the next stop with one front brake and the rear one across from it: half the force is left, from a pedal lower by the stroke
/// that circuit's piston no longer meets anything in.
#[test]
fn a_rusted_brake_pipe_takes_half_the_brakes_with_it() {
    let mut c = car(Gearing::Twin);
    c.shift(Lever::Drive);
    c.accelerate(1.0);
    while c.reading().road < 100.0 {
        c.run(0.1);
    }
    c.accelerate(0.0);
    let stops = |c: &mut CarRig| {
        c.brake();
        c.run(0.5);
        let r = c.reading().brakes;
        c.brake();
        c.run(0.5);
        r
    };
    let whole = stops(&mut c);
    let walls = [0; 3].map(|_| c.rust_pipe());
    let by_hand = 0.7e-3 - 150e-6 * libm::pow(15.0, 0.523);
    assert!((walls[2] - by_hand).abs() < 0.02e-3, "{walls:?}, {by_hand}");
    let held = stops(&mut c);
    assert!(!held.burst.0 && (held.holds / whole.holds - 1.0).abs() < 0.02, "{held:?}");
    c.rust_pipe();
    let half = stops(&mut c);
    println!("{whole:.3?}\n{half:.3?}");
    assert!(half.burst.0 && (half.holds / whole.holds - 0.5).abs() < 0.02, "{half:?}");
    assert!(half.circuits[0] < 1e5 && half.pedal.0 > whole.pedal.0 + 0.03 && !half.pedal.1, "{half:?}");
    // 0.2 µL/s a pascal of its hole for the 1.5 kPa the fluid stands over it.
    c.run(10.0);
    assert!(c.reading().brakes.burst.1 > 2e-6, "what it lost is made up from the reservoir");
}

/// Two salted winters behind a torn boot fill the clearance of its front left piston with rust over 2 mm of its length, which holds `30 MPa × π 57 × 2 mm²` = 10.7 kN. Stopping
/// hard, that wheel's pads come on by so much less than the other's, and the car pulls to the right; let go, they stay on. The disc heats, swells and is pressed harder,
/// until it is past 500 °C, dark red, the car held back from 80 to some 50 km/h on the same pedal; and then its pads, that waste away at that heat, have worn themselves loose.
#[test]
fn a_caliper_rusted_fast_pulls_and_drags() {
    let mut c = car(Gearing::Twin);
    c.shift(Lever::Drive);
    c.accelerate(1.0);
    while c.reading().road < 100.0 {
        c.run(0.1);
    }
    assert!(c.tear_boot());
    c.step();
    let holds = c.reading().brakes.stuck;
    assert!((holds / (30e6 * core::f64::consts::PI * 0.057 * 0.002) - 1.0).abs() < 1e-9, "{holds}");
    c.accelerate(0.0);
    c.brake();
    c.run(0.7);
    let on = c.reading().brakes;
    c.brake();
    c.run(0.5);
    let (off, from) = (c.reading().brakes, c.reading().time);
    println!("on {on:?}\noff {off:?}");
    assert!(on.sides[0] < 0.75 * on.sides[1] && on.sides[0] > 0.0, "{on:?}");
    assert!(off.sides[1] < 50.0 && off.sides[0] > 1_000.0, "{off:?}");
    let (mut hottest, mut slowest, mut lets_go) = (0.0_f64, f64::INFINITY, None);
    for _ in 0..3_000 {
        let road = c.reading().road;
        c.accelerate((0.03 * (80.0 - road) + 0.12).clamp(0.0, 0.7));
        c.run(0.1);
        let r = c.reading();
        (hottest, slowest) = (hottest.max(r.brakes.discs[0]), slowest.min(r.road));
        if r.brakes.sides[0] < 50.0 && lets_go.is_none() {
            lets_go = Some(r.time - from);
        }
    }
    let r = c.reading();
    println!("{hottest:.0} °C at most, {slowest:.0} km/h at least, let go after {lets_go:.0?} s, {:?}", r.brakes);
    assert!((450.0..750.0).contains(&hottest) && r.brakes.discs[1] < 60.0, "{hottest} {:?}", r.brakes);
    assert!(
        slowest < 65.0 && r.road > 75.0 && lets_go.is_some_and(|t| (20.0..120.0).contains(&t)),
        "{slowest} {lets_go:?}"
    );
    assert!(!c.tear_boot());
    c.run(1.0);
    assert!(c.reading().brakes.sides[0] < 50.0);
}
