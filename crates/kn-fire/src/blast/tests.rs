//! Gas gathering and lit, against published figures.

use super::*;

fn space(litres: f64, share: f64) -> Headspace {
    Headspace { volume: CubicMeters::new(litres / 1e3), share }
}

fn room() -> Kelvin {
    Kelvin::from_celsius(25.0).unwrap()
}

/// Sealed and strong: 6.8 bar at the best mixture (NFPA 68), and near 3 bar at 10 %, where a perfect gas burnt without loss reaches
/// four times its pressure. Too rich gives less than the best, and past the limits nothing lights.
#[test]
fn hydrogen_shut_in_reaches_its_published_pressure() {
    let strong = Pascals::new(20e5);
    let bar = |x: f64| space(5.0, x).spark(&HYDROGEN, room(), strong).map(|b| b.pressure.value() / 1e5);
    let shares = [0.03, 0.05, 0.10, 0.296, 0.60, 0.80];
    let at = shares.map(bar);
    println!("{at:?}");
    assert!((at[3].unwrap() / 6.8 - 1.0).abs() < 0.03);
    assert!((at[2].unwrap() / 3.0 - 1.0).abs() < 0.1);
    assert!(at[1].unwrap() < 0.5 && at[4].unwrap() < at[3].unwrap());
    assert!(at[0].is_none() && at[5].is_none());
}

/// EN 62485-2's ventilation, `Q = 0.05 n I C / 1000` m³/h, is five times what keeps the gas at its lower limit: 12 V of
/// 100 Ah boosted at 20 mA/Ah asks 0.6 m³/h, a pair of 16.8 cm² openings, and 0.42 L of gas an ampere-hour in each cell
/// then stands at 0.8 %.
#[test]
fn the_standards_vent_keeps_a_fifth_of_the_limit() {
    let cells_amps = 6.0 * 0.020 * 100.0;
    let asked = 0.05 * cells_amps;
    let air = draught(SquareMeters::new(28e-4 * asked));
    assert!((air.value() * 3_600.0 / asked - 1.0).abs() < 1e-9);
    let mut s = space(40.0, 0.0);
    for _ in 0..3_600 {
        s.breathe(CubicMetersPerSecond::new(0.42e-3 * cells_amps / 3_600.0), air, Seconds::new(1.0));
    }
    println!("{:.3} %", 100.0 * s.share());
    assert!((s.share() / 0.008 - 1.0).abs() < 0.05);
    assert!(s.spark(&HYDROGEN, room(), Pascals::new(1.0)).is_none());
}

/// Any step gives the same share, and a weak box bursts where a strong one only holds what is left unburnt.
#[test]
fn a_weak_box_bursts_and_a_strong_one_keeps_the_rest() {
    let (gas, air) = (CubicMetersPerSecond::new(2e-6), CubicMetersPerSecond::new(1e-6));
    let (mut one, mut many) = (space(40.0, 0.0), space(40.0, 0.0));
    one.breathe(gas, air, Seconds::new(3_600.0));
    (0..3_600).for_each(|_| many.breathe(gas, air, Seconds::new(1.0)));
    assert!((one.share() - many.share()).abs() < 1e-12 && one.share() > 0.09);
    let burst = one.spark(&HYDROGEN, room(), Pascals::new(30e3)).unwrap();
    println!("{burst:?} at {:.3}", many.share());
    assert!(burst.burst && burst.energy.value() > 20e3 && one.share() <= 0.0);
    let held = many.spark(&HYDROGEN, room(), Pascals::new(20e5)).unwrap();
    assert!(!held.burst && held.energy.value() <= 0.0 && many.share() < 1e-9);
}
