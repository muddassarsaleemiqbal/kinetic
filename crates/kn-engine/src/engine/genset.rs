//! MECH-06: a 100 kVA, 1,500 rpm genset's block loads and rejection against ISO 8528-5's classes.

use core::f64::consts::PI;

use kn_units::Meters;

use super::rig::Shaft;
use super::*;
use crate::air::{AirPath, Compressor, Rotor, Turbine, Turbo};
use crate::combustion::Timing;
use crate::friction::{ChenFlynn, OilGrade, OilPump};
use crate::governor::Governor;
use crate::spec::{Cycle, Fuel, Geometry, Layout};

/// Set speed, rad/s (a four-pole alternator at 50 Hz).
const SET: f64 = 1500.0 * PI / 30.0;
/// Rated electrical power, W (100 kVA at 0.8 power factor), and the alternator's efficiency.
const RATED: f64 = 80e3;
const ALTERNATOR: f64 = 0.93;
/// Engine, flywheel and rotor, kg·m²: `H = J ω² / 2S` = 0.30 s on 100 kVA.
const INERTIA: f64 = 2.43;
/// The smoke limiter's least `λ` in a transient.
const LIMITER: f64 = 1.18;
/// The wastegate's controller (decisions §248): PI on the 3.0 bar limit, a 1 bar proportional band, a 1 s reset, a
/// 0.2 s actuator.
const BOOST: Boost = Boost { limit: 3.0e5, band: 1.0e5, drive: 0.5e5, lag: 0.2, reset: 1.0 };

/// The set's 3.6 L turbocharged, charge-cooled four (98 × 120 mm): 548 N·m at 1,500 rpm is 19 bar BMEP. Built for load
/// acceptance (decisions §244): a turbine a quarter smaller than one matched at rated, so the wastegate holds the boost
/// at rated and the set carries 1.85 bar at 40 % load; a transient smoke limit of `λ` 1.18; a PI wastegate controller
/// that holds the limit at rated without a cycle (§248).
fn engine() -> EngineSpec {
    let geometry =
        Geometry::new(Meters::new(0.098), Meters::new(0.120), Meters::new(0.200), 17.0, 4, Cycle::FourStroke).unwrap();
    let rated = 0.13;
    EngineSpec {
        geometry,
        layout: Layout::Inline,
        fuel: Fuel::diesel(),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 2500.0 / kn_math::det::pow(rated, 1.75),
            blower: None,
            turbo: Some(Turbo {
                compressor: Compressor::typical(0.048),
                turbine: Turbine {
                    diameter: 0.045,
                    area: 2.65e-4,
                    variable: false,
                    wastegate: 2.25e-4,
                    eta_max: 0.72,
                    bsr_best: 0.7,
                },
                rotor: Rotor::scaled(0.048),
            }),
            intercooler: 0.75,
            intercooler_loss: 8e3 / (rated * rated),
            throttle: 0.0,
            idle: 0.0,
            egr: 0.0,
            egr_cooler: 0.0,
            boost_volume: 5e-3,
            intake_volume: 2e-3,
            exhaust_volume: 2.5e-3,
            tailpipe: 0.0,
        },
        breathing: 0.92,
        tuning: None,
        friction: ChenFlynn::diesel(),
        oil: OilGrade::sae_15w40(),
        pump: OilPump::sized(4.0e5, SET, 5.0e5),
        reciprocating: 2.0,
        balance_shafts: true,
        inertia: INERTIA,
        leak: 3e-6,
        injection: Injection { soc: 4.0 * PI / 180.0, smoke_lambda: LIMITER, ..Injection::common_rail(0.115e-3) },
        spark: Spark::typical(25.0),
        boost: Some(BOOST),
        thermal: Thermal::default(),
        governor: Some(Governor::placed(SET, 0.0, INERTIA, 650.0, 10.0)),
    }
}

/// The shaft load of `fraction` of rated electrical power at `omega`: constant power while the AVR holds the
/// voltage, falling as `(f/48 Hz)²` below 48 Hz where it rolls the voltage off with the frequency. Returns the load
/// linearised at `omega` as `(l₀, l₁)`.
fn load(fraction: f64, omega: f64) -> (f64, f64) {
    let knee = 48.0 / 50.0 * SET;
    let p = fraction * RATED / ALTERNATOR;
    let w = omega.max(1.0);
    // T = p / ω above the knee, p ω / knee² below.
    let (t, slope) = if w >= knee { (p / w, -p / (w * w)) } else { (p * w / (knee * knee), p / (knee * knee)) };
    (-(t - slope * w), -slope)
}

/// One genset run at `hz` from no load: `steps` of (time, fraction). Returns the frequency trace (per unit) at
/// 240 Hz and the lowest `λ` seen.
fn run(steps: &[(f64, f64)], until: f64, hz: u32) -> (Vec<f64>, f64) {
    let dt = 1.0 / f64::from(hz);
    let mut e = Engine::new(engine(), 0.0, 101_325.0, 298.15, 363.15).unwrap();
    let mut shaft = Shaft { theta: 0.0, omega: SET, inertia: INERTIA };
    let every = hz / 240;
    let n = (until * f64::from(hz)).round();
    let (mut trace, mut lowest) = (Vec::new(), f64::MAX);
    let mut k = 0_u32;
    while f64::from(k) < n {
        let t = f64::from(k) * dt;
        let fraction = steps.iter().rfind(|s| s.0 <= t).map_or(0.0, |s| s.1);
        let out = e.step(&Inputs::warm(shaft.theta, shaft.omega, dt, 0.0));
        let (l0, l1) = load(fraction, shaft.omega);
        shaft.step(&out, l0, l1, dt);
        if e.books.fuel > 0.0 {
            lowest = lowest.min(e.lambda);
        }
        if k.is_multiple_of(every) {
            trace.push(shaft.omega / SET);
        }
        k += 1;
    }
    (trace, lowest)
}

/// A step's dip (or rise), per cent, and its recovery into ±2 %, s, from the trace's sample `at` on.
fn transient(trace: &[f64], at: usize, window: usize) -> (f64, f64) {
    let part = &trace[at..(at + window).min(trace.len())];
    let dip = part.iter().fold(0.0_f64, |m, &f| if (f - 1.0).abs() > m.abs() { f - 1.0 } else { m });
    let last = part.iter().rposition(|&f| (f - 1.0).abs() > 0.02).map_or(0, |j| j + 1);
    (100.0 * dip, f64::from(u32::try_from(last).unwrap()) / 240.0)
}

/// A step from `from` to `to` (fractions of rated) at 5 s after the set has settled at `from`, reached through the
/// guide's 15-point steps 7 s apart: the dip (or rise), per cent, its recovery into ±2 %, s, whether it settles inside
/// ±1.5 % within 10 s, and the lowest `λ` seen.
fn step(from: f64, to: f64) -> (f64, f64, bool, f64) {
    let mut steps = Vec::new();
    let mut t = 5_u32;
    let mut at = 0.0;
    while at < from - 1e-9 {
        at = (at + 0.15).min(from);
        steps.push((f64::from(t), at));
        t += 7;
    }
    steps.push((f64::from(t), to));
    let (trace, lowest) = run(&steps, f64::from(t + 10), 240);
    let at = usize::try_from(t * 240).unwrap();
    let (dip, recovery) = transient(&trace, at, 10 * 240);
    let end = trace.len() - 240;
    let settled = trace[end..].iter().all(|f| (f - 1.0).abs() <= 0.015);
    (dip, recovery, settled, lowest)
}

/// G2 (ISO 8528-5 Table 4): a dip within 10 % (a rejection's rise within 12 %), recovery into ±2 % within 5 s.
fn g2(dip: f64, recovery: f64) -> bool {
    let limit = if dip > 0.0 { 12.0 } else { 10.0 };
    dip.abs() <= limit && recovery <= 5.0
}

#[test]
fn mech_06_the_genset_takes_its_block_loads_inside_iso_8528_5() {
    let mut lowest = f64::MAX;
    let mut row = |name: &str, from: f64, to: f64| {
        let (dip, recovery, settled, low) = step(from, to);
        lowest = lowest.min(low);
        let class = if g2(dip, recovery) { "inside G2" } else { "outside G2" };
        println!("{name}: {dip:+.2} %, into ±2 % in {recovery:.2} s, settled {settled}: {class}");
        (dip, recovery, settled)
    };
    // (a) The case's block loads: 0 → 40 %, 0 → 60 % and the 40 → 100 % second step, and the smaller second steps,
    // pass G2 (not within 0.5 points of its dip) and settle inside ±1.5 %.
    for (name, from, to) in [
        ("0→40 %", 0.0, 0.4),
        ("0→60 %", 0.0, 0.6),
        ("40→60 %", 0.4, 0.6),
        ("40→70 %", 0.4, 0.7),
        ("40→100 %", 0.4, 1.0),
    ] {
        let (dip, recovery, settled) = row(name, from, to);
        assert!(g2(dip, recovery) && settled && dip.abs() < 9.5, "{name}: {dip} %, {recovery} s");
    }
    // (b) 100 → 0 % rejection: the rise inside +12 %, settled inside ±1.5 %.
    let (rise, recovery, settled) = row("100→0 %", 1.0, 0.0);
    assert!(rise > 0.0 && g2(rise, recovery) && settled && rise < 11.5, "100→0 %: {rise} %, {recovery} s");
    // (c) 0 → 100 % in one step fails G2 on its dip.
    let (dip, _, _) = row("0→100 %", 0.0, 1.0);
    assert!(dip < -10.5, "one step passes G2: {dip} %");
    // The smoke limiter holds: λ never below its setting.
    println!("lowest λ {lowest:.3}");
    assert!(lowest >= LIMITER - 1e-9, "λ {lowest}");
}

#[test]
fn mech_06_240_hz_agrees_with_24_khz() {
    // The same 0 → 60 % step at 240 Hz and at 24 kHz: the dip within 0.3 points, the recovery within 0.1 s.
    let (a, _) = run(&[(2.0, 0.6)], 8.0, 240);
    let (b, _) = run(&[(2.0, 0.6)], 8.0, 24_000);
    let (da, ra) = transient(&a, 2 * 240, 6 * 240);
    let (db, rb) = transient(&b, 2 * 240, 6 * 240);
    println!("240 Hz: {da:+.2} % in {ra:.2} s; 24 kHz: {db:+.2} % in {rb:.2} s");
    assert!((da - db).abs() <= 0.3, "dip {da} vs {db}");
    assert!((ra - rb).abs() <= 0.1, "recovery {ra} vs {rb}");
}

/// What the boost does at rated, over the last seconds of a hold.
struct Rated {
    /// The boost's least and greatest, bar.
    boost: (f64, f64),
    /// The wastegate actuator's least and greatest opening.
    gate: (f64, f64),
    /// Brake specific fuel consumption over the window, g/kWh.
    bsfc: f64,
}

/// The set with the boost controller `boost`, brought to rated through the guide's 15-point steps 7 s apart and held
/// there for 20 s; read over the last 10 s.
fn rated(boost: Boost) -> Rated {
    let (hz, hold, window) = (240_u32, 20.0, 10.0);
    let dt = 1.0 / f64::from(hz);
    let mut spec = engine();
    spec.boost = Some(boost);
    let mut e = Engine::new(spec, 0.0, 101_325.0, 298.15, 363.15).unwrap();
    let mut shaft = Shaft { theta: 0.0, omega: SET, inertia: INERTIA };
    let steps: Vec<(f64, f64)> =
        (0..7).map(|j| (5.0 + 7.0 * f64::from(j), (0.15 * f64::from(j + 1)).min(1.0))).collect();
    let until = steps.last().unwrap().0 + hold;
    let n = (until * f64::from(hz)).round();
    let mut r = Rated { boost: (f64::MAX, f64::MIN), gate: (f64::MAX, f64::MIN), bsfc: 0.0 };
    let (mut fuel, mut work) = (None, 0.0);
    let mut k = 0_u32;
    while f64::from(k) < n {
        let t = f64::from(k) * dt;
        let fraction = steps.iter().rfind(|s| s.0 <= t).map_or(0.0, |s| s.1);
        let out = e.step(&Inputs::warm(shaft.theta, shaft.omega, dt, 0.0));
        let (l0, l1) = load(fraction, shaft.omega);
        let brake = shaft.step(&out, l0, l1, dt);
        if t >= until - window {
            let b = e.air.p_boost / 1e5;
            r.boost = (r.boost.0.min(b), r.boost.1.max(b));
            r.gate = (r.gate.0.min(e.actuator), r.gate.1.max(e.actuator));
            fuel.get_or_insert(e.books.fuel);
            work += brake * shaft.omega * dt;
        }
        k += 1;
    }
    r.bsfc = (e.books.fuel - fuel.unwrap()) * 1e3 / (work / 3.6e6);
    r
}

#[test]
fn mech_06_the_wastegate_holds_its_limit_at_rated_without_a_cycle() {
    // §244's proportional controller (a 0.2 bar band, no integral, a 1 s actuator) cycles at rated: the boost swings
    // over 0.1 bar about a mean above the limit.
    let proportional = rated(Boost { limit: 3.0e5, band: 0.2e5, drive: 0.5e5, lag: 1.0, reset: 0.0 });
    // The PI controller holds the 3.0 bar limit within ±0.01 bar, its actuator still.
    let pi = rated(BOOST);
    for (name, r) in [("proportional", &proportional), ("PI", &pi)] {
        let (b, g) = (r.boost, r.gate);
        println!(
            "{name}: boost {:.3}..{:.3} bar, wastegate {:.3}..{:.3}, BSFC {:.1} g/kWh",
            b.0, b.1, g.0, g.1, r.bsfc
        );
    }
    assert!(proportional.boost.1 - proportional.boost.0 > 0.1, "no cycle: {:?}", proportional.boost);
    assert!(pi.boost.0 >= 2.99 && pi.boost.1 <= 3.01, "boost {:?}", pi.boost);
    assert!(pi.gate.1 - pi.gate.0 < 0.01, "wastegate {:?}", pi.gate);
}
