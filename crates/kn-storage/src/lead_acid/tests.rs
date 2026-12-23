//! DC-06, DC-07 and ST-02: a lead-acid battery's sag, Peukert runtime, cold capacity, cold cranking and freezing.

#![expect(clippy::as_conversions, reason = "test arithmetic on step counts and times")]

use kn_units::{Amps, Coulombs, Kilograms, Ohms};

use super::{cell, cell_heat, cranking_cell, freezing_point};
use crate::cell::{Cell, CellSpec};

/// DC-06's battery (`validation.md` §2.1): 12 V, six cells, 100 Ah at C20, Peukert `k` = 1.20, 10 mΩ.
fn dc06() -> CellSpec {
    cell(Coulombs::from_amp_hours(100.0), 1.20, Ohms::new(0.01 / 6.0)).unwrap()
}

/// Seconds a cell of `spec` at `celsius` carries `amps` from full before its charge is spent, in steps of `dt`, and
/// its battery's voltage (six cells) after the first step.
fn run(spec: &CellSpec, celsius: f64, amps: f64, dt: f64) -> (f64, f64) {
    let mut c = Cell::new(spec, 273.15 + celsius);
    let first = 6.0 * c.advance(spec, amps, dt).terminal;
    let mut t = dt;
    while !c.exhausted(spec) && t < 40.0 * 3600.0 {
        c.advance(spec, amps, dt);
        t += dt;
    }
    (t, first)
}

/// DC-06 (`validation.md` §2.1; Linden & Reddy §23.3; Doerffel & Sharkh 2006). At 50 A from full, by hand: the
/// terminal reads `12.72 − 50 × 0.01` = 12.220 V at once, and Peukert's law gives `20 (5/50)^1.2` = 1.2619 h, 75.71
/// min (63.10 Ah). Tolerances 0.5 % and 2 %, at 240 steps a second. After the cut-off, an hour's rest lets the bound
/// charge back into the available well: it delivers again.
#[test]
fn dc06_sag_and_peukert_runtime_at_c_over_2() {
    let spec = dc06();
    let (t, first) = run(&spec, 25.0, 50.0, 1.0 / 240.0);
    assert!((first - 12.220).abs() / 12.220 < 0.005, "under load {first} V");
    let minutes = t / 60.0;
    assert!((minutes - 75.71).abs() / 75.71 < 0.02, "runtime {minutes} min");
    println!("DC-06: {first:.4} V under 50 A (12.220), runtime {minutes:.2} min (75.71)");
    // Rest an hour, then draw again.
    let mut c = Cell::new(&spec, 298.15);
    while !c.exhausted(&spec) {
        c.advance(&spec, 50.0, 1.0);
    }
    let spent = c.open_circuit(&spec);
    for _ in 0..3600 {
        c.advance(&spec, 0.0, 1.0);
    }
    assert!(!c.exhausted(&spec) && c.open_circuit(&spec) > spent + 0.1, "the rest gives charge back");
}

/// Peukert holds across the table's span, not only at DC-06's rate: C/20, C/5, C/1 and 3C within 1 %.
#[test]
fn the_wells_run_peukerts_time_at_every_constant_current() {
    let spec = dc06();
    for amps in [5.0, 20.0, 100.0, 300.0] {
        let (t, _) = run(&spec, 25.0, amps, 0.5);
        let want = 20.0 * 3600.0 * libm::pow(5.0 / amps, 1.2);
        assert!((t - want).abs() / want < 0.01, "{amps} A: {t} s, Peukert {want} s");
    }
}

/// DC-07 (`validation.md` §2.1; IEEE Std 485-2020 Table 1; Linden & Reddy §23.4). At the 20-hour rate the battery
/// gives 100 Ah at 25 °C, `100 / 1.40` = 71.4 Ah at 0 °C and 50–55 % at −18 °C (±5 % on the factor). Its `R_0` rises
/// monotonically into the cold, 1.8–2.0 times at 0 °C, so at 50 A it sags at least 0.4 V deeper.
#[test]
fn dc07_cold_capacity_and_deeper_sag() {
    let spec = dc06();
    let ah = |celsius: f64| run(&spec, celsius, 5.0, 10.0).0 * 5.0 / 3600.0;
    let (warm, zero, frost) = (ah(25.0), ah(0.0), ah(-18.0));
    assert!((warm - 100.0).abs() < 1.0, "25 °C: {warm} Ah");
    assert!((zero / warm - 1.0 / 1.40).abs() / (1.0 / 1.40) < 0.05, "0 °C: {zero} Ah");
    assert!((frost / warm - 0.525).abs() / 0.525 < 0.05, "−18 °C: {frost} Ah");
    let r = |celsius: f64| spec.impedance(273.15 + celsius, 1.0).r0;
    let ratio = r(0.0) / r(25.0);
    assert!((1.8..=2.0).contains(&ratio) && r(-18.0) > r(0.0), "R_0 rises {ratio}×");
    let sag = |celsius: f64| {
        let c = Cell::new(&spec, 273.15 + celsius);
        let e = 6.0 * c.open_circuit(&spec);
        e - run(&spec, celsius, 50.0, 1.0 / 240.0).1
    };
    let deeper = sag(0.0) - sag(25.0);
    assert!(deeper >= 0.4, "0 °C sags {deeper} V deeper at 50 A");
    println!(
        "DC-07: C20 capacity {warm:.2} / {zero:.2} / {frost:.2} Ah at 25 / 0 / −18 °C; R_0 {ratio:.3}× at 0 °C; {deeper:.3} V deeper"
    );
}

/// ST-02 (`machines-storage.md` §6.2; SAE J537; EN 50342-1). A 90 Ah, 760 CCA battery is made to hold 7.2 V after
/// 30 s at 760 A at −18 °C, SAE J537's definition of its rating, so a healthy full battery holds it (to 0.01 V, the
/// fit's), its cells warming by their own heat as the tested battery's do. Half flat at −18 °C, or aged to twice
/// its resistance, the same draw sags it under 7 V within 10 s, below a starter solenoid's hold-in: it will not crank.
#[test]
fn st02_cold_cranking_holds_its_rating() {
    let heat = cell_heat(Kilograms::new(23.0));
    let spec = cranking_cell(Coulombs::from_amp_hours(90.0), 1.25, Amps::new(760.0), heat).unwrap();
    let crank = |z: f64, growth: f64, seconds: f64| {
        let mut c = Cell::new(&spec, 273.15 - 18.0);
        c.set_state_of_charge(&spec, z);
        c.growth = growth;
        let mut v = 0.0;
        for _ in 0..(seconds * 240.0) as usize {
            let step = c.advance(&spec, 760.0, 1.0 / 240.0);
            c.set_temperature(&spec, c.temperature() + step.heat / 240.0 / heat.value());
            v = 6.0 * step.terminal;
        }
        v
    };
    let (ten, thirty) = (crank(1.0, 1.0, 10.0), crank(1.0, 1.0, 30.0));
    assert!((thirty - 7.2).abs() < 0.01, "30 s: {thirty} V");
    // What it falls by as its acid runs down at the plates, it gains by warming: the crank is near level.
    assert!((ten - thirty).abs() < 0.2, "10 s: {ten} V");
    let (flat, aged) = (crank(0.5, 1.0, 10.0), crank(1.0, 2.0, 10.0));
    assert!(flat < 7.0 && aged < 7.0, "half flat {flat} V, aged {aged} V");
    println!("ST-02: 760 A at −18 °C: {ten:.3} V at 10 s (EN 50342-1 asks 7.5 V), {thirty:.3} V at 30 s");
}

/// ST-02's freezing (Linden & Reddy §23.3): at 5 % charge the acid's specific gravity is 1.109 and it freezes near
/// −9 °C, so a night at −10 °C freezes it and it carries nothing; full, it holds to below −60 °C. Warmed to 0 °C it
/// thaws.
#[test]
fn st02_a_flat_battery_freezes_and_opens() {
    let spec = dc06();
    assert!(freezing_point(1.0) < 273.15 - 60.0);
    let mut flat = Cell::new(&spec, 298.15);
    flat.set_state_of_charge(&spec, 0.05);
    let mut full = Cell::new(&spec, 298.15);
    flat.set_temperature(&spec, 273.15 - 10.0);
    full.set_temperature(&spec, 273.15 - 10.0);
    assert!(flat.frozen() && !full.frozen());
    assert!(flat.companion(&spec, 1.0).1.is_infinite(), "frozen, it opens");
    assert_eq!(flat.advance(&spec, 10.0, 1.0).current, 0.0);
    flat.set_temperature(&spec, 273.15);
    assert!(!flat.frozen());
}

/// How long a real battery carries each current down to 10.02, 10.50 and 10.80 V at 25 °C: the maker's table of a CSB GPL121000 (12 V,
/// 103.8 Ah over 20 h, 3.2 mΩ).
const HOURS: [f64; 12] = [1.0 / 12.0, 1.0 / 6.0, 0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 5.0, 8.0, 10.0, 20.0];
const TABLE: [(f64, [f64; 12]); 3] = [
    (10.02, [375.0, 266.0, 207.0, 125.0, 72.4, 51.7, 40.7, 29.0, 18.8, 12.1, 9.93, 5.22]),
    (10.50, [317.0, 240.0, 194.0, 120.0, 71.1, 50.9, 40.2, 28.6, 18.5, 11.9, 9.81, 5.19]),
    (10.80, [283.0, 219.0, 183.0, 115.0, 68.9, 49.6, 39.3, 27.9, 18.2, 11.8, 9.66, 5.09]),
];

/// From five minutes at 375 A to twenty hours at 5, a battery made from no more than its capacity, its resistance and the Peukert
/// exponent that its table's one hour and twenty give (1.145) falls to each of the three voltages within 14 % of the maker's time.
/// With plates whose resistance did not rise as they emptied it carried 266 A for a quarter longer than the real one.
#[test]
fn it_falls_to_its_cut_off_when_a_real_one_does() {
    let peukert = 20.0_f64.ln() / (71.1_f64 / 5.19).ln();
    let spec = cell(Coulombs::from_amp_hours(103.8), peukert, Ohms::new(0.0032 / 6.0)).unwrap();
    for (cut, amps) in TABLE {
        for (hours, amps) in HOURS.into_iter().zip(amps) {
            let (mut c, mut t, want) = (Cell::new(&spec, 298.15), 0.0, 3600.0 * hours);
            while !c.exhausted(&spec) && 6.0 * c.advance(&spec, amps, 1.0).terminal > cut {
                t += 1.0;
            }
            println!("{amps} A to {cut} V: {t} s of {want:.0}");
            assert!((t / want - 1.0).abs() < 0.14, "{amps} A to {cut} V: {t} s of {want}");
        }
    }
}
