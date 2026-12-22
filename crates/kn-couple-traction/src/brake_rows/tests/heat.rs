//! Drag braking against the tests of tread-braked wheels in Bracciali and others' review (*Machines* 13, 2025), and what
//! the heat does to a composite block's grip.

use kn_units::{Kelvin, Meters, MetersPerSecond, NewtonMeters, Pascals, Seconds, Watts};

use super::rigging::rigging;
use crate::{Lining, Rubbed};

const AIR: Kelvin = Kelvin::STANDARD_AMBIENT;
/// The Gotthard's descent as EN 13979-1's drag brake test has it: 60 km/h.
const SPEED: MetersPerSecond = MetersPerSecond::new(60.0 / 3.6);

/// The rims' temperature, °C, after `minutes` of `power` on each wheel under `lining`.
fn dragged(lining: Lining, power: f64, minutes: f64) -> f64 {
    let mut rims = Rubbed::rims(lining, Meters::new(0.46), AIR);
    let mut t = 0.0;
    while t < minutes * 60.0 {
        rims.step(Watts::new(2.0 * power), (SPEED, AIR), Seconds::new(1.0));
        t += 1.0;
    }
    rims.temperature.value() - 273.15
}

/// 50 kW a wheel at 60 km/h for half an hour takes an organic block's wheel near the 500 °C its tread was measured at on
/// the Velim ring, and the middle of its rim, 380 °C on a bench at 30 to 50 kW; a cast-iron block's runs cooler by the
/// heat the block keeps, 330 against 380 there. Left to run, it cools in the hour after to under 150 °C.
#[test]
fn a_dragged_wheel_heats_as_the_brake_rings_measured() {
    let k = Lining::Steady(0.25);
    let (organic, iron, light) =
        (dragged(k, 50e3, 30.0), dragged(Lining::CastIron, 50e3, 30.0), dragged(k, 30e3, 45.0));
    println!("organic {organic:.0}, cast iron {iron:.0}, organic at 30 kW {light:.0} °C");
    assert!(organic > 380.0 && organic < 520.0, "{organic}");
    assert!((iron / organic - 330.0 / 380.0).abs() < 0.03, "{iron} for {organic}");
    assert!(light > 280.0 && light < 400.0, "{light}");
    let mut rims = Rubbed::rims(k, Meters::new(0.46), Kelvin::from_celsius(organic).unwrap());
    for _ in 0..3_600 {
        rims.step(Watts::new(0.0), (SPEED, AIR), Seconds::new(1.0));
    }
    assert!(rims.temperature.value() < 423.15, "{:?}", rims.temperature);
}

/// The same step taken a second or a minute at a time comes to the same within 2 %.
#[test]
fn a_rim_heats_alike_at_any_step() {
    let at = |h: f64| {
        let mut rims = Rubbed::rims(Lining::CastIron, Meters::new(0.46), AIR);
        let mut t = 0.0;
        while t < 1_800.0 {
            rims.step(Watts::new(6e4), (SPEED, AIR), Seconds::new(h));
            t += h;
        }
        rims.temperature.value()
    };
    assert!((at(60.0) / at(0.25) - 1.0).abs() < 0.02, "{} {}", at(60.0), at(0.25));
}

/// A wagon on K-blocks held to 60 km/h down a long grade by a steady pressure loses its grip as its wheels pass 300 °C, down
/// to three quarters of it, and one on cast iron keeps its own.
#[test]
fn a_composite_block_fades_on_a_long_grade() {
    let pressure = Pascals::new(1.5e5);
    let end = |lining: Lining| {
        let r = rigging(lining);
        let mut rims = Rubbed::rims(lining, r.radius, AIR);
        let mut torque = NewtonMeters::new(0.0);
        for _ in 0..3_600 {
            torque = r.torque(pressure, SPEED, rims.temperature);
            let power = torque.value() * SPEED.value() / r.radius.value();
            rims.step(Watts::new(power), (SPEED, AIR), Seconds::new(1.0));
        }
        (torque.value() / r.torque(pressure, SPEED, AIR).value(), rims.temperature.value() - 273.15)
    };
    let (k, iron) = (end(Lining::Steady(0.25)), end(Lining::CastIron));
    println!("K-block {k:?}, cast iron {iron:?}");
    assert!(k.0 < 0.95 && k.0 >= 0.75 && k.1 > 300.0, "{k:?}");
    assert!((iron.0 - 1.0).abs() < 1e-12);
}
