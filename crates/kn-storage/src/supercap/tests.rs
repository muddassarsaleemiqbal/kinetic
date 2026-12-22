//! ST-05: a supercapacitor's constant-current charge and discharge, and its self-discharge, against the closed forms.

#![expect(clippy::as_conversions, reason = "test arithmetic on step counts and times")]

use kn_units::{Amps, Farads, Kelvin, Ohms, Seconds, Volts};

use super::{Supercap, SupercapSpec};

/// A 2.7 V cell of about 3000 F at its rating (`C₀` 2000 F rising 400 F/V: the shape of Zubieta & Bonert's cell,
/// scaled; an estimate), 0.3 mΩ, six in series.
fn spec(leak: f64) -> SupercapSpec {
    SupercapSpec {
        c0: Farads::new(2000.0),
        kv: 400.0,
        esr: Ohms::new(0.3e-3),
        leak: Ohms::new(leak),
        rated: Volts::new(2.7),
        series: 6,
    }
}

const DT: f64 = 1.0 / 240.0;

/// Runs `current` (discharge positive) from `from` volts a cell for `seconds` at 240 Hz; checks every step's cell
/// voltage against `V(q₀ − I t)` and returns the terminal energy delivered (trapezoid) and the cell voltage reached.
fn run(from: f64, current: f64, seconds: f64) -> (f64, f64) {
    let s = spec(f64::INFINITY);
    let mut cap = Supercap::new(s, Volts::new(from));
    let q0 = s.charge(from);
    let steps = (seconds / DT).round() as usize;
    let mut last = 6.0 * (from - s.esr.value() * current);
    let mut delivered = 0.0;
    for k in 1..=steps {
        let v = cap.advance(Amps::new(current), Seconds::new(DT)).value();
        delivered += 0.5 * (last + v) * current * DT;
        last = v;
        let want = s.volts(q0 - current * k as f64 * DT);
        let got = cap.volts().value() / 6.0;
        assert!((got - want).abs() <= 2e-3 * want.abs().max(1e-3), "step {k}: {got} vs {want}");
    }
    (delivered, cap.volts().value() / 6.0)
}

/// ST-05 (`machines-storage.md` §6.2; Zubieta & Bonert 2000). Charged from empty at 100 A to its rating, and
/// discharged at 200 A from its rating for 25 s: each step's voltage is `V(q)` of the charge passed, and the energy at
/// the terminals is `n [E(V₁) − E(V₀)]` plus (or less) the series loss `n R I² t`, both within 0.2 %.
#[test]
fn st05_constant_current_voltage_and_energy() {
    let s = spec(f64::INFINITY);
    let seconds = s.charge(2.7) / 100.0;
    let seconds = (seconds / DT).floor() * DT;
    let (delivered, v1) = run(0.0, -100.0, seconds);
    let want = -(6.0 * (s.energy(v1) - s.energy(0.0)) + 6.0 * s.esr.value() * 100.0 * 100.0 * seconds);
    assert!((delivered - want).abs() < 2e-3 * want.abs(), "charge: {delivered} J vs {want} J");
    let (out, v2) = run(2.7, 200.0, 25.0);
    let want_out = 6.0 * (s.energy(2.7) - s.energy(v2)) - 6.0 * s.esr.value() * 200.0 * 200.0 * 25.0;
    assert!((out - want_out).abs() < 2e-3 * want_out, "discharge: {out} J vs {want_out} J");
    println!(
        "ST-05: charge to {v1:.4} V in {seconds:.2} s takes {:.1} kJ (closed form {:.1}); discharge to {v2:.4} V gives \
         {:.2} kJ ({:.2})",
        -delivered / 1e3,
        -want / 1e3,
        out / 1e3,
        want_out / 1e3
    );
}

/// ST-05's self-discharge: 72 hours open from 2.7 V through a 500 Ω leak follows `C₀ ln(V/V₀) + k_V (V − V₀) = −t/R`,
/// within 0.2 %, whether stepped a second at a time or skipped in one call.
#[test]
fn st05_self_discharge_follows_the_closed_form() {
    let s = spec(500.0);
    let t = 72.0 * 3600.0;
    let f = |v: f64| 2000.0 * (v / 2.7).ln() + 400.0 * (v - 2.7) + t / 500.0;
    let (mut lo, mut hi) = (1e-6, 2.7);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if f(mid) > 0.0 { hi = mid } else { lo = mid }
    }
    let want = 0.5 * (lo + hi);
    let mut stepped = Supercap::new(s, Volts::new(2.7));
    for _ in 0..(72 * 3600) {
        stepped.advance(Amps::ZERO, Seconds::new(1.0));
    }
    let mut skipped = Supercap::new(s, Volts::new(2.7));
    skipped.advance(Amps::ZERO, Seconds::new(t));
    let error = |cap: &Supercap| (cap.volts().value() / 6.0 - want) / want;
    for cap in [&stepped, &skipped] {
        assert!(error(cap).abs() < 2e-3, "{} vs {want}", cap.volts().value() / 6.0);
    }
    println!(
        "ST-05: 72 h through 500 Ω leaves {want:.4} V of 2.7 V a cell; stepped {:+.1e}, skipped {:+.1e}",
        error(&stepped),
        error(&skipped)
    );
}

/// The companion line is the step at no current, and its slope the step's to first order.
#[test]
fn the_companion_is_the_step_linearised() {
    let s = spec(500.0);
    let cap = Supercap::new(s, Volts::new(2.0));
    let dt = Seconds::new(DT);
    let (e, r) = cap.companion(dt);
    let at = |i: f64| cap.clone().advance(Amps::new(i), dt).value();
    assert!((at(0.0) - e.value()).abs() < 1e-12);
    let slope = (at(-1.0) - at(1.0)) / 2.0;
    assert!((slope - r.value()).abs() < 1e-6 * r.value(), "{slope} vs {}", r.value());
}

/// At its rated 2.7 V and 65 °C it is at the end of its life after 1,500 h: four fifths of its capacitance, twice its
/// resistance. At 25 °C it takes sixteen times as long, and at 2.95 V a cell `2^2.5` = 5.7 times less. Held on it vents.
#[test]
fn it_ages_by_its_voltage_and_its_warmth() {
    let s = spec(f64::INFINITY);
    let hold = |volts: f64, celsius: f64, hours: f64| {
        let mut cap = Supercap::new(s, Volts::new(volts));
        for _ in 0..1000 {
            // A charger holds it: its charge topped up as its capacitance goes.
            cap.age(Kelvin::from_celsius(celsius).unwrap(), Seconds::new(3.6 * hours));
            cap.volts = volts;
        }
        cap
    };
    let old = hold(2.7, 65.0, 1_500.0);
    assert!((old.aged() - 1.0).abs() < 1e-9);
    assert!((old.spec().c0.value() - 1600.0).abs() < 1e-6 && (old.spec().esr.value() - 0.6e-3).abs() < 1e-9);
    assert!((hold(2.7, 25.0, 1_500.0).aged() - 1.0 / 16.0).abs() < 1e-9);
    assert!((hold(2.95, 65.0, 100.0).aged() - 5.657 / 15.0).abs() < 1e-4);
    let gone = hold(2.7, 65.0, 3_100.0);
    assert!(gone.vented() && gone.companion(Seconds::new(DT)).1.value() > 1e9);
}
