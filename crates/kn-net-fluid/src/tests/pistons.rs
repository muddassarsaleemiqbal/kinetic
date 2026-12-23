//! The piston compressor: what it gives and takes against makers' figures, its torque through a turn, two stages against one, and what running
//! it past its duty does.

#![expect(clippy::as_conversions, reason = "counts of steps, far under 2^53")]

use core::f64::consts::TAU;

use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMeters, Kelvin, Pascals, RadiansPerSecond, Seconds};

use super::actuate::{AMBIENT, slopes_hold};
use super::close;
use crate::{AIR, ATMOSPHERE, PistonCompressor, PistonSpec};

/// A direct-driven workshop pump: two pistons of 80 cm³ at 1,450 r/min.
const SWEPT: CubicMeters = CubicMeters::new(160e-6);
const RATE: f64 = 1_450.0 * TAU / 60.0;
const DT: f64 = 1.0 / 240.0;

fn pump(spec: PistonSpec) -> PistonCompressor {
    let mut c = PistonCompressor::new(Node::REFERENCE, spec, AIR, (ATMOSPHERE, AMBIENT));
    Element::<f64>::set_motion(&mut c, RATE, 0.0);
    c
}
fn single() -> PistonSpec {
    PistonSpec::single(SWEPT, 2, RadiansPerSecond::new(RATE))
}

/// Turns it for `seconds` in steps of `dt` against `bar`: its mean and its greatest torque, N·m.
fn turned(c: &mut PistonCompressor, bar: f64, seconds: f64, dt: f64) -> (f64, f64) {
    let (ctx, line) = (Ctx { dt: Seconds::new(dt), omega: RadiansPerSecond::ZERO }, [bar * 1e5]);
    let steps = (seconds / dt).round() as u32;
    let (mut sum, mut most) = (0.0, 0.0_f64);
    for _ in 0..steps {
        let (rate, angle) = Element::<f64>::motion(c);
        c.commit(&ctx, &line);
        (sum, most) = (sum + c.torque().value(), most.max(c.torque().value()));
        Element::<f64>::set_motion(c, rate, (angle + rate * dt) % TAU);
    }
    (sum / f64::from(steps), most)
}

/// What it gives, L/min of free air, and the power it takes for each, kW a m³/min, at `bar`, its head at `head` °C.
fn gives(spec: PistonSpec, bar: f64) -> (f64, f64, f64) {
    let mut c = pump(spec);
    // Up to its running heat, an hour in long steps.
    turned(&mut c, bar, 5.0, DT);
    turned(&mut c, bar, 3_600.0, 0.05);
    let (torque, _) = turned(&mut c, bar, 5.0, DT);
    let free = 6e4 * c.free_air().value();
    (free, torque * RATE / free, c.temperatures()[1].to_celsius())
}

/// Makers' direct-driven pumps of this size give 55 to 70 % of what they sweep at 8 bar, for 6.5 to 9 kW at the shaft a m³/min, and their air
/// leaves at 180 to 230 °C. They give more at a lower pressure, and one stage is nearly done by 16 bar.
#[test]
fn it_gives_and_takes_what_a_workshop_one_does() {
    let sweeps = 6e4 * SWEPT.value() * RATE / TAU;
    let rows = [0.5, 4.0, 8.0, 12.0, 16.0].map(|bar| (bar, gives(single(), bar)));
    for (bar, (free, power, leaves)) in rows {
        println!(
            "{bar:>4} bar: {free:.0} L/min, {:.0} %, {power:.2} kW/(m³/min), {leaves:.0} °C",
            100.0 * free / sweeps
        );
    }
    let (_, (free, power, leaves)) = rows[2];
    assert!((0.52..0.70).contains(&(free / sweeps)) && (6.5..9.0).contains(&power) && (180.0..235.0).contains(&leaves));
    assert!(rows.is_sorted_by(|a, b| a.1.0 > b.1.0), "it gives more against more");
    assert!(rows[4].1.0 < 0.6 * rows[0].1.0);
}

/// Over 12 bar a second stage behind a cooled pipe gives more air from the same first stage, for less work each, and cooler. The pressure
/// between the two settles near the root of the whole rise.
#[test]
fn two_stages_do_better_at_high_pressure() {
    let two = PistonSpec::two_stage(SWEPT, 2, RadiansPerSecond::new(RATE), Pascals::from_bar(12.0));
    let ((one, dear, hot), (both, cheap, cool)) = (gives(single(), 12.0), gives(two, 12.0));
    println!("one stage {one:.0} L/min, {dear:.2}, {hot:.0} °C; two {both:.0} L/min, {cheap:.2}, {cool:.0} °C");
    assert!(both > 1.15 * one && cheap < 0.92 * dear && cool < hot - 40.0);
    let mut c = pump(two);
    turned(&mut c, 12.0, 60.0, DT);
    let between = c.between().value() / 1e5;
    println!("{between:.2} bar between them");
    assert!((2.0..3.6).contains(&between), "{between}");
}

/// Its pistons' push through a turn adds up to the work its air takes, however the turn is cut into steps, and its peak is two to three and a half
/// times its mean; backwards it takes the same. Held unloaded it only rubs.
#[test]
fn its_torque_beats_with_its_pistons() {
    let mut c = pump(single());
    // Whole turns: 24 of them.
    let whole = 24.0 * TAU / RATE;
    let (fine, peak) = turned(&mut c, 8.0, whole, whole / 24_000.0);
    let (coarse, _) = turned(&mut c, 8.0, whole, whole / 240.0);
    let work = c.squeezes(9.0133e5) / TAU;
    println!("mean {fine:.3} N·m, in tens a turn {coarse:.3}; peak {peak:.1}; its air's work {work:.3}");
    close(coarse / fine, 1.0, 0.01);
    assert!((0.8..1.0).contains(&(work / fine)), "{work} {fine}");
    assert!((2.0..3.8).contains(&(peak / fine)), "{peak}");
    Element::<f64>::set_motion(&mut c, -RATE, 0.0);
    let (back, _) = turned(&mut c, 8.0, whole, whole / 24_000.0);
    close(back / -fine, 1.0, 0.02);
    Element::<f64>::set_motion(&mut c, RATE, 0.0);
    c.unload(true);
    let (idle, _) = turned(&mut c, 8.0, whole, DT);
    assert!(idle < 0.15 * fine && c.flow().value() == 0.0, "{idle}");
}

/// Worked three minutes in five its head levels off and its valves are good for years. Run on, it is some 50 °C hotter, and its valves coke:
/// after enough of that it gives a fraction of its air.
#[test]
fn past_its_duty_its_valves_coke() {
    let worked = |on: f64| {
        let mut c = pump(single());
        // Four hours in five-minute rounds.
        let mut hottest = 0.0_f64;
        for _ in 0..48 {
            Element::<f64>::set_motion(&mut c, RATE, 0.0);
            turned(&mut c, 8.0, 300.0 * on, 0.1);
            hottest = c.temperatures()[0].to_celsius();
            Element::<f64>::set_motion(&mut c, 0.0, 0.0);
            turned(&mut c, 0.0, 300.0 * (1.0 - on), 0.1);
        }
        (hottest, 4.0 * on / c.carbon())
    };
    let (eased, pushed) = (worked(0.6), worked(1.0));
    println!("at 60 %: head {:.0} °C, valves {:.0} h; run on: {:.0} °C, {:.0} h", eased.0, eased.1, pushed.0, pushed.1);
    assert!(eased.0 < pushed.0 - 12.0 && pushed.1 < 0.6 * eased.1);
    let clean = gives(single(), 8.0);
    let mut c = pump(single());
    c.set_carbon(1.0);
    turned(&mut c, 8.0, 3_600.0, 0.1);
    let (free, leaves) = (6e4 * c.free_air().value(), c.temperatures()[1].to_celsius());
    println!("clean {:.0} L/min at {:.0} °C, coked {free:.0} at {leaves:.0}", clean.0, clean.2);
    assert!(free < 0.5 * clean.0);
}

/// Its slopes are its flows', and high up it draws less.
#[test]
fn its_slopes_hold() {
    let mut c = pump(single());
    slopes_hold("a piston compressor", &c, &[[1e5], [6.9e5], [8.3e5]]);
    let sea = c.law(9e5).0;
    c.set_air(Pascals::new(0.8 * ATMOSPHERE.value()), Kelvin::STANDARD_AMBIENT);
    assert!(c.law(9e5).0 < 0.8 * sea);
}
