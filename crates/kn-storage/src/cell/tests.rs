//! ST-01: the two-RC cell's pulse and rest against the analytical exponentials.

#![expect(clippy::as_conversions, reason = "test arithmetic on step counts and times")]

use kn_units::{Coulombs, Ohms, Seconds, Volts};

use super::{Cell, CellSpec, Chemistry, Ocv, POINTS, T_REF};

/// A 5 Ah cell with a sloping open-circuit voltage, 3.0 to 4.2 V, and an impedance of an NMC cell's size.
fn spec() -> CellSpec {
    let mut v = [0.0; POINTS];
    for (k, slot) in v.iter_mut().enumerate() {
        *slot = 3.0 + 1.2 * k as f64 / 20.0;
    }
    CellSpec {
        chemistry: Chemistry::Nmc,
        capacity: Coulombs::from_amp_hours(5.0),
        ocv: Ocv::new(v, 0.0),
        r0: Ohms::new(0.010),
        r1: Ohms::new(0.005),
        tau1: Seconds::new(5.0),
        r2: Ohms::new(0.008),
        tau2: Seconds::new(100.0),
        activation: 3000.0,
        hysteresis: Volts::ZERO,
        hysteresis_rate: 0.0,
        charge_efficiency: 1.0,
        self_discharge: 0.0,
        window: (Volts::new(3.0), Volts::new(4.2)),
        wells: None,
    }
}

/// ST-01 (`machines-storage.md` §6.2; Plett 2015, vol. 1, ch. 2). From full and at rest, 10 A for 30 s and then 120 s
/// of rest at 240 steps a second. By hand, with constant current the pairs follow `V_k = R_k I (1 − e^(−t/τ_k))` and
/// then decay as `V_k(t_1) e^(−(t − t_1)/τ_k)`; the charge falls by `I t / Q`, and the terminal reads
/// `OCV(z) − R_0 I − V_1 − V_2`. Every step must be within 0.05 %; it is exact but for the open-circuit voltage read
/// at the step's start, a few microvolts.
#[test]
fn st01_a_pulse_and_its_recovery_follow_the_exponentials() {
    let spec = spec();
    let mut cell = Cell::new(&spec, T_REF);
    let dt = 1.0 / 240.0;
    let q = spec.capacity.value();
    let (i_pulse, t_pulse) = (10.0, 30.0);
    let pair = |r: f64, tau: f64, t: f64| {
        if t <= t_pulse {
            r * i_pulse * (1.0 - libm::exp(-t / tau))
        } else {
            r * i_pulse * (1.0 - libm::exp(-t_pulse / tau)) * libm::exp(-(t - t_pulse) / tau)
        }
    };
    let mut worst: f64 = 0.0;
    for n in 1..=(150 * 240) {
        let t = n as f64 * dt;
        let i = if t <= t_pulse + 1e-9 { i_pulse } else { 0.0 };
        let (e, r) = cell.companion(&spec, dt);
        let step = cell.advance(&spec, i, dt);
        assert!((step.terminal - (e - r * i)).abs() < 1e-12, "the step lands on its own line");
        let z = 1.0 - i_pulse * t.min(t_pulse) / q;
        let want = spec.ocv.volts(z, T_REF) - spec.r0.value() * i - pair(0.005, 5.0, t) - pair(0.008, 100.0, t);
        worst = worst.max((step.terminal - want).abs() / want);
    }
    assert!(worst < 5e-4, "worst error {worst:.2e}");
    // Rested two minutes, the slow pair still holds most of its voltage: the recovery is not yet over.
    let (v1, v2) = cell.polarisation();
    assert!(v1.abs() < 1e-8 && (v2 - pair(0.008, 100.0, 150.0)).abs() < 1e-9, "{v1} {v2}");
}

/// Hysteresis moves exactly with charge passed (Plett vol. 1 §2.7): after discharging `Q/κ` coulombs from zero,
/// `h = −(1 − e^(−1))`.
#[test]
fn hysteresis_moves_by_the_charge_passed() {
    let mut spec = spec();
    spec.hysteresis = Volts::new(0.02);
    spec.hysteresis_rate = 50.0;
    let mut cell = Cell::new(&spec, T_REF);
    // Q/κ = 18,000 / 50 = 360 C: 36 s at 10 A.
    for _ in 0..(36 * 240) {
        cell.advance(&spec, 10.0, 1.0 / 240.0);
    }
    let want = -(1.0 - libm::exp(-1.0));
    assert!((cell.hysteresis() - want).abs() < 1e-9, "{}", cell.hysteresis());
}

/// A shorted cell far above its fitted temperatures only drains: its charge never rises, its heat never goes
/// negative and it ends at its over-discharge floor (the temperature laws hold their edge values, §186).
#[test]
fn a_shorted_cell_in_runaway_only_drains() {
    let mut spec = spec();
    spec.self_discharge = 1e-7;
    let mut v = [0.0; POINTS];
    for (k, slot) in v.iter_mut().enumerate() {
        *slot = 3.0 + 1.2 * k as f64 / 20.0;
    }
    spec.ocv = Ocv::new(v, 1e-4);
    let mut cell = Cell::new(&spec, 1500.0);
    cell.set_short(0.005);
    let mut last = cell.state_of_charge();
    for _ in 0..20_000 {
        let step = cell.advance(&spec, 0.0, 0.05);
        let z = cell.state_of_charge();
        assert!(z <= last + 1e-15 && step.heat >= -1e-9, "charge {last} → {z}, heat {}", step.heat);
        last = z;
    }
    assert!(last < 0.0, "ends at {last}");
}
