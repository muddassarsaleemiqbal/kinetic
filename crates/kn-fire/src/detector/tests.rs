//! The detectors against hand sums from the published fits.

use super::*;
use crate::pool::{Fuel, Pool};
use kn_units::SquareMeters;

const FRAME: Seconds = Seconds::new(1.0 / 60.0);

/// Alpert: 1 MW 4 m under a ceiling and 3 m aside warms the jet by 5.38 (1000 / 3)^⅔ / 4 = 64.7 K and drives it at 0.195 · 10 · 2 / 3^⅚ = 1.56 m/s. A head
/// of index 50 in it warms by 1.25 / 50 of the difference a second: 1.6 K/s at first, so by its rate it calls at once, and with 57 °C alone after 34 s.
#[test]
fn a_jet_warms_a_head() {
    let air = Kelvin::from_celsius(20.0).unwrap();
    let jet = Jet::under(Watts::new(1e6), Meters::new(4.0), Meters::new(3.0), 0.0, air);
    assert!((jet.gas.value() - air.value() - 64.7).abs() < 0.2 && (jet.speed.value() - 1.56).abs() < 0.01);
    let calls_after = |rises: Option<f64>| {
        let mut head = HeatHead { rises, ..HeatHead::common(air) };
        (1..10_000).find(|_| head.step(&jet, FRAME)).map(|n| f64::from(n) / 60.0).unwrap()
    };
    let hand = 50.0 / jet.speed.value().sqrt() * (64.7_f64 / (64.7 - 37.0)).ln();
    assert!((calls_after(None) / hand - 1.0).abs() < 0.02, "{} of {hand}", calls_after(None));
    assert!(calls_after(Some(8.3 / 60.0)) < 0.1);
}

/// A tenth of a square metre of diesel: smoke calls within seconds, where the heat it makes would take a plain heat head minutes or for ever. Dust calls too, at 18 times soot's mass.
#[test]
fn smoke_calls_first_and_dust_calls_falsely() {
    let air = Kelvin::from_celsius(20.0).unwrap();
    let heat = Pool { fuel: Fuel::DIESEL, area: SquareMeters::new(0.1) }.heat_release();
    let jet = Jet::under(heat, Meters::new(4.0), Meters::new(2.0), 0.06 / 42.6e6, air);
    let mut head = SmokeHead::default();
    let after = (1..10_000).find(|_| head.step(&jet, FRAME)).map(|n| f64::from(n) / 60.0).unwrap();
    assert!(after < 10.0, "{after}");
    let mut plain = HeatHead { rises: None, ..HeatHead::common(air) };
    assert!((0..60 * 600).all(|_| !plain.step(&jet, FRAME)));
    // 200 mg/m³ of road dust, a passing truck's cloud, throws aside what 11 mg/m³ of soot does.
    let mut head = SmokeHead::default();
    let speed = MetersPerSecond::new(1.0);
    let cloud = |dust: f64| Jet { speed, dust: KilogramsPerCubicMeter::new(dust), ..Jet::still(air) };
    assert!((0..600).any(|_| head.step(&cloud(2e-4), FRAME)));
    head = SmokeHead::default();
    assert!((0..600).all(|_| !head.step(&cloud(1e-4), FRAME)));
}

/// The standard's pan of heptane, 0.1 m² at 25 m (some 140 kW, 35 % of it radiated: 6 W/m²), is seen after 3 s, for it puffs 2.5 times a second. A manifold as bright is not, until a
/// four-bladed fan turning at 180 rpm chops it 12 times a second.
#[test]
fn an_eye_sees_what_flickers() {
    let flux = 0.35 * 140e3 / (4.0 * core::f64::consts::PI * 625.0);
    let calls = |often: f64| {
        let mut eye = FlameEye::default();
        (0..60 * 5).any(|_| eye.step(flux, often, FRAME))
    };
    let pan = puffs(Meters::new(0.357));
    assert!((pan - 2.51).abs() < 0.02 && calls(pan));
    assert!(!calls(0.0) && calls(4.0 * 180.0 / 60.0) && !calls(4.0 * 1500.0 / 60.0));
}

/// One call rings, two start the count, a hand on the button holds it, and a panel whose battery is flat does nothing.
#[test]
fn a_panel_waits_for_two_and_for_whoever_is_inside() {
    let dt = Seconds::new(1.0);
    let mut panel = Panel::default();
    assert_eq!(panel.step(&[true, false], true, false, dt), Called::Alarm);
    assert_eq!(panel.step(&[true, true], true, false, dt), Called::Leave(30.0));
    (0..10).for_each(|_| _ = panel.step(&[true, true], true, false, dt));
    assert_eq!(panel.step(&[true, true], true, true, dt), Called::Leave(30.0));
    let goes = (1..100).find(|_| panel.step(&[true, true], true, false, dt) == Called::Released);
    assert_eq!(goes, Some(30));
    let mut flat = Panel { battery: Seconds::new(1.0), ..Panel::default() };
    assert_eq!(flat.step(&[true, true], false, false, dt), Called::Quiet);
}

/// 200 °C over one stretch of it at 1 m/s: 85 of 180 K, `30 ln(180 / 95)` = 19 s, and it does not mend.
#[test]
fn a_cable_melts_where_it_is_hot() {
    let air = Kelvin::from_celsius(20.0).unwrap();
    let mut cable = HeatCable::engine_bay(air);
    let hot = Kelvin::from_celsius(200.0).unwrap();
    let after = (1..10_000).find(|_| cable.step(hot, MetersPerSecond::new(1.0), FRAME)).map(|n| f64::from(n) / 60.0);
    assert!((after.unwrap() - 19.2).abs() < 0.2, "{after:?}");
    assert!(cable.step(air, MetersPerSecond::new(1.0), Seconds::new(1e4)));
}
