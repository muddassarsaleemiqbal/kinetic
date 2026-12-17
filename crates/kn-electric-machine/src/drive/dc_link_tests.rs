//! The DC link against hand calculations.

use kn_units::{Farads, Ohms, Seconds, Volts, Watts};

use super::{Chopper, DcLink, Feed, SIX_PULSE};

const STEP: Seconds = Seconds::new(1.0 / 240.0);

/// A rectifier from 400 V behind 0.1 Ω under a steady 20 kW settles where `g (E − V) V = P`:
/// `V = (E + √(E² − 4 P / g)) / 2`.
#[test]
fn a_rectifier_settles_where_its_drop_meets_the_load() {
    let e = SIX_PULSE * 400.0;
    let mut link = DcLink::new(
        Farads::new(2e-3),
        Feed::Rectifier(Volts::new(400.0), Ohms::new(0.1)),
        Volts::new(800.0),
        Volts::new(e),
    );
    for _ in 0..2_400 {
        link.step(Watts::new(20e3), STEP);
    }
    let want = 0.5 * (e + libm::sqrt(e * e - 4.0 * 20e3 * 0.1));
    assert!((link.voltage().value() - want).abs() < 1e-6, "{} V, expected {want} V", link.voltage().value());
    assert!((link.fed().value() - 20e3).abs() < 1e-3, "{} W", link.fed().value());
}

/// Braking into a diode rectifier: it cannot take power back, so 5 kW returned charges a 2 mF link from its no-load
/// 540.2 V to a 700 V trip in `C (V_trip² − V₀²) / 2P` = 39.6 ms, and the inverter then stops returning it. Tolerance
/// a step.
#[test]
fn regen_into_a_rectifier_trips_the_link_on_overvoltage() {
    let e = SIX_PULSE * 400.0;
    let mut link = DcLink::new(
        Farads::new(2e-3),
        Feed::Rectifier(Volts::new(400.0), Ohms::new(0.1)),
        Volts::new(700.0),
        Volts::new(e),
    );
    let want = 2e-3 * (700.0 * 700.0 - e * e) / (2.0 * 5e3);
    let mut t = 0.0;
    while !link.tripped() && t < 1.0 {
        link.step(Watts::new(-5e3), STEP);
        t += STEP.value();
    }
    assert!((t - want).abs() <= STEP.value(), "tripped at {t} s, expected {want} s");
    let held = link.voltage().value();
    link.step(Watts::new(-5e3), STEP);
    assert!((link.voltage().value() - held).abs() < 1e-9 && link.voltage().value().is_finite());
}

/// With a chopper of 20 Ω across 620–650 V, the same braking never trips the link, and the resistor burns what the
/// motor returns.
#[test]
fn a_chopper_holds_the_link_and_burns_the_braking_power() {
    let e = SIX_PULSE * 400.0;
    let chopper = Chopper { resistor: Ohms::new(20.0), on: Volts::new(650.0), off: Volts::new(620.0) };
    let mut link = DcLink::new(
        Farads::new(2e-3),
        Feed::Rectifier(Volts::new(400.0), Ohms::new(0.1)),
        Volts::new(700.0),
        Volts::new(e),
    )
    .with_chopper(chopper);
    let mut burnt = 0.0;
    let mut max = 0.0_f64;
    for k in 0..24_000 {
        link.step(Watts::new(-5e3), STEP);
        max = max.max(link.voltage().value());
        if k >= 2_400 {
            burnt += link.braked().value();
        }
    }
    assert!(!link.tripped(), "tripped at {max} V");
    let mean = burnt / 21_600.0;
    assert!((mean - 5e3).abs() < 1e-6 * 5e3, "the chopper burnt {mean} W of 5 kW");
}

/// A traction link on a 350 V battery behind 0.05 Ω takes 20 kW of regen back into the battery at
/// `V = (E + √(E² + 4 P / g)) / 2`; with the battery's contactor opened it charges and trips, its voltage finite.
#[test]
fn a_battery_takes_regen_and_its_loss_trips_the_link() {
    let mut link = DcLink::new(
        Farads::new(1e-3),
        Feed::Battery(Volts::new(350.0), Ohms::new(0.05)),
        Volts::new(450.0),
        Volts::new(350.0),
    );
    for _ in 0..2_400 {
        link.step(Watts::new(-20e3), STEP);
    }
    let want = 0.5 * (350.0 + libm::sqrt(350.0 * 350.0 + 4.0 * 20e3 * 0.05));
    assert!((link.voltage().value() - want).abs() < 1e-6, "{} V, expected {want} V", link.voltage().value());
    link.feed = Feed::None;
    for _ in 0..240 {
        link.step(Watts::new(-20e3), STEP);
    }
    assert!(link.tripped() && link.voltage().value().is_finite());
}
