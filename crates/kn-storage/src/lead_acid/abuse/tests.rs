//! Charging, gassing, drying, sulphate and frost against hand figures, on DC-06's 100 Ah cell.

use kn_units::{Coulombs, Ohms};

use crate::cell::{Cell, CellSpec, Step};
use crate::lead_acid::{cell, freezing_point, ice};

fn spec() -> CellSpec {
    cell(Coulombs::from_amp_hours(100.0), 1.20, Ohms::new(0.01 / 6.0)).unwrap()
}

/// A cell at 25 °C charged to `z`.
fn at(spec: &CellSpec, z: f64) -> Cell {
    let mut c = Cell::new(spec, 298.15);
    c.set_state_of_charge(spec, z);
    c
}

/// Holds `volts` on it for a step of `dt`, as a charger does.
fn hold(c: &mut Cell, spec: &CellSpec, volts: f64, dt: f64) -> Step {
    let (e, r) = c.companion(spec, dt);
    c.advance(spec, (e - volts) / r, dt)
}

/// Ampere-hours it gives at its 20-hour rate until it is spent.
fn gives(mut c: Cell, spec: &CellSpec) -> f64 {
    let mut t = 0.0;
    while !c.exhausted(spec) && t < 40.0 * 3600.0 {
        c.advance(spec, 5.0, 10.0);
        t += 10.0;
    }
    5.0 * t / 3600.0
}

/// Half flat on 14.4 V it starts at the charge law's `(2.4 − 2.03) / (4.2 mΩ × (1 + 0.888 × 0.5 / 0.501) − 1.0 mΩ)` = 53.5 A,
/// the last what its polarisation has yet to take up, and tapers; full, all it takes is its gassing, `0.02 e^(11 × 0.17)` = 0.130 A, and
/// `0.28 V / 3.73 Ω` = 0.075 A.
#[test]
fn a_charge_tapers_to_the_gassing() {
    let spec = spec();
    let mut c = at(&spec, 0.5);
    let first = (0..50).map(|_| hold(&mut c, &spec, 2.4, 0.001)).last().unwrap();
    println!("half flat: {:?}", first);
    let took = first.gassing - first.current;
    assert!((took / 53.5 - 1.0).abs() < 0.03, "{took} A");
    let mut hours = 0.0;
    while c.state_of_charge() < 0.9 {
        hold(&mut c, &spec, 2.4, 1.0);
        hours += 1.0 / 3600.0;
    }
    println!("from half to nine tenths in {hours:.1} h");
    assert!((1.5..10.0).contains(&hours), "{hours} h");
    let mut c = at(&spec, 1.0);
    let last = (0..3_600).map(|_| hold(&mut c, &spec, 2.4, 1.0)).last().unwrap();
    let took = last.gassing - last.current;
    println!("full: {took:.3} A, {last:?}");
    assert!((took / 0.205 - 1.0).abs() < 0.05, "{took} A");
}

/// 10 A forced into a full cell all goes to gas: it stands at `2.23 + ln(10 / 0.02) / 11` = 2.795 V, and its books close: what the
/// charger gives is its heat, what the gas carries and what it stores.
#[test]
fn a_full_cell_forced_gasses_all_it_is_given() {
    let spec = spec();
    let mut c = at(&spec, 1.0);
    for _ in 0..2_400 {
        let s = c.advance(&spec, -10.0, 1.0 / 240.0);
        let books = s.equilibrium * s.current + s.reversible - s.heat - s.gas + 10.0 * s.terminal;
        assert!(books.abs() < 1e-6 * 10.0 * s.terminal, "{books} W unaccounted for in {s:?}");
        assert!(s.terminal < 3.0, "{s:?}");
    }
    let s = c.advance(&spec, -10.0, 1.0 / 240.0);
    println!("{s:?}");
    assert!((s.terminal - 2.795).abs() < 0.01 && s.gassing > 9.5, "{s:?}");
}

/// A regulator stuck at 16 V (2.667 V a cell) gasses `0.02 e^(11 × 0.437)` = 2.44 A: by Faraday 0.82 g of water an hour, the 200 g over
/// the plates in 10 days. After 30, two thirds of the plates' height is dry and gone from its capacity; topped up it is back.
#[test]
fn an_overcharged_cell_boils_dry_and_is_topped_up() {
    let spec = spec();
    let mut c = at(&spec, 1.0);
    let whole = gives(c.clone(), &spec);
    let day = |c: &mut Cell, n: u32| {
        for _ in 0..n * 1_440 {
            hold(c, &spec, 16.0 / 6.0, 60.0);
        }
        c.condition()
    };
    let ten = day(&mut c, 10);
    let want = 1.0 - 2.44 * 240.0 * 0.336 / 800.0;
    assert!((ten.water - want).abs() < 0.01 && ten.active() > 0.99, "{ten:?}, want {want}");
    let thirty = day(&mut c, 20);
    let left = gives(c.clone(), &spec);
    println!("after 30 days: {thirty:?}, {left:.0} of {whole:.0} Ah");
    assert!((left / whole - thirty.active()).abs() < 0.05 && left < 0.6 * whole, "{left} of {whole} Ah");
    c.top_up();
    assert!(gives(c, &spec) > 0.98 * whole);
}

/// Left flat at 25 °C for 90 days it has half its plates, and charged again gives half its charge; at 35 °C it takes 45; stood at 80 %
/// it loses nothing.
#[test]
fn a_battery_left_flat_sulphates() {
    let spec = spec();
    let stood = |z: f64, celsius: f64, days: u32| {
        let mut c = at(&spec, z);
        c.set_temperature(&spec, 273.15 + celsius);
        for _ in 0..days * 24 {
            c.advance(&spec, 0.0, 3_600.0);
        }
        c
    };
    assert!((stood(0.0, 25.0, 90).condition().sulphate - 0.5).abs() < 1e-9);
    assert!((stood(0.0, 35.0, 45).condition().sulphate - 0.5).abs() < 1e-9);
    assert!(stood(0.85, 25.0, 30).condition().sulphate <= 0.0);
    let mut c = stood(0.0, 25.0, 90);
    let whole = gives(at(&spec, 1.0), &spec);
    c.set_state_of_charge(&spec, 1.0);
    let left = gives(c, &spec);
    println!("sulphated: {left:.0} of {whole:.0} Ah");
    // Peukert's law on half a battery takes a little more.
    assert!((0.40..0.51).contains(&(left / whole)), "{left} of {whole} Ah");
}

/// A flat cell's acid, 1.10, freezes at −7.8 °C. At −10 °C an eighth of it is ice, whole again when it thaws; at −20 °C, where only acid
/// of 1.171 is liquid, `1 − 0.10 / 0.171` = 41 % is, and its case cracks: thawed, its acid runs out and it is dead for good.
#[test]
fn a_flat_battery_left_in_a_hard_frost_cracks() {
    let spec = spec();
    let share = ice(0.0, 253.15);
    assert!((share - (1.0 - 0.10 / 0.170_833)).abs() < 1e-3, "{share}");
    assert!(ice(0.0, freezing_point(0.0) + 0.01) <= 0.0 && ice(1.0, 253.15) <= 0.0 && ice(0.0, 200.0) >= 1.0);
    let night = |z: f64, celsius: f64| {
        let mut c = at(&spec, z);
        c.set_temperature(&spec, 273.15 + celsius);
        let iced = c.frozen();
        c.set_temperature(&spec, 288.15);
        for _ in 0..24 {
            c.advance(&spec, 0.0, 3_600.0);
        }
        (iced, c)
    };
    let (iced, mild) = night(0.0, -10.0);
    assert!(iced && !mild.condition().cracked && mild.condition().water >= 1.0);
    let (iced, mut hard) = night(0.0, -20.0);
    assert!(iced && hard.condition().cracked && hard.companion(&spec, 1.0).1.is_infinite(), "{:?}", hard.condition());
    hard.top_up();
    assert!(hard.companion(&spec, 1.0).1.is_infinite(), "a cracked case holds no water");
    assert!(!night(1.0, -20.0).0, "a full one does not freeze");
}
