//! M1's per-engine cost: `cargo run --release -p kn-engine --example m1 [engines] [seconds]`.
//!
//! Steps a mixed fleet (default 1,000) of governed engines at 240 Hz on one thread: a 4.5 L diesel four, a 6.7 L VGT
//! diesel six with its DOC, DPF and SCR, and a 2.0 L boosted petrol four, a third each, at set speeds from 1,200 to
//! 2,400 rpm under 20–70 % of their torque, ramped in over a
//! four-second warm-up. Each engine turns its own shaft. Prints the cost per engine per step, in
//! microseconds, against the design's 1.2 µs.

use core::f64::consts::PI;
use std::error::Error;
use std::time::Instant;

use kn_engine::air::{AirPath, Compressor, Rotor, Turbine, Turbo};
use kn_engine::combustion::Timing;
use kn_engine::engine::{Boost, Engine, EngineSpec, Injection, Inputs, Spark, Thermal};
use kn_engine::exhaust::{Aftertreatment, Doc, Dpf, Scr, Treated};
use kn_engine::friction::{ChenFlynn, OilGrade, OilPump};
use kn_engine::governor::Governor;
use kn_engine::spec::{Cycle, Fuel, Geometry, Layout};
use kn_units::Meters;

const DT: f64 = 1.0 / 240.0;
/// The design's estimate, µs per engine per step.
const BUDGET: f64 = 1.2;

/// A turbo of compressor `d`, turbine `d_t` and area `area` (VGT if `variable`, else with a wastegate of `gate`).
fn turbo(d: f64, d_t: f64, area: f64, variable: bool, gate: f64) -> Turbo {
    Turbo {
        compressor: Compressor::typical(d),
        turbine: Turbine { diameter: d_t, area, variable, wastegate: gate, eta_max: 0.72, bsr_best: 0.7 },
        rotor: Rotor::scaled(d),
    }
}

fn air(rated: f64, turbo: Turbo, throttle: f64, volumes: (f64, f64, f64)) -> AirPath {
    AirPath {
        filter: 2500.0 / kn_math::det::pow(rated, 1.75),
        blower: None,
        turbo: Some(turbo),
        intercooler: 0.75,
        intercooler_loss: 8e3 / (rated * rated),
        throttle,
        idle: if throttle > 0.0 { 1e-5 } else { 0.0 },
        egr: 0.0,
        egr_cooler: 0.0,
        boost_volume: volumes.0,
        intake_volume: volumes.1,
        exhaust_volume: volumes.2,
        tailpipe: 0.0,
    }
}

/// Engine `k` of the fleet, its set speed (rad/s), its load (N·m) and whether it has the aftertreatment line.
fn fleet(k: u32) -> Result<(EngineSpec, f64, f64, bool), Box<dyn Error>> {
    let set = (1200.0 + 1200.0 * f64::from(k % 7) / 6.0) * PI / 30.0;
    let share = 0.2 + 0.5 * f64::from(k % 5) / 4.0;
    let geometry = |b: f64, s: f64, l: f64, r: f64, n: usize| {
        Geometry::new(Meters::new(b), Meters::new(s), Meters::new(l), r, n, Cycle::FourStroke)
            .map_err(|e| format!("{e:?}"))
    };
    let (spec, peak, line) = match k % 3 {
        0 => (
            EngineSpec {
                geometry: geometry(0.108, 0.123, 0.203, 17.0, 4)?,
                layout: Layout::Inline,
                fuel: Fuel::diesel(),
                timing: Timing::four_stroke(),
                air: air(0.17, turbo(0.053, 0.050, 5.4e-4, false, 2e-4), 0.0, (6e-3, 2e-3, 3e-3)),
                breathing: 0.92,
                friction: ChenFlynn::diesel(),
                oil: OilGrade::sae_15w40(),
                pump: OilPump::sized(4.0e5, 2200.0 * PI / 30.0, 5.0e5),
                reciprocating: 2.2,
                balance_shafts: true,
                inertia: 1.6,
                leak: 3e-6,
                injection: Injection { soc: 6.0 * PI / 180.0, ..Injection::common_rail(0.100e-3) },
                spark: Spark::typical(25.0),
                boost: Some(Boost { limit: 2.6e5, band: 0.2e5, drive: 0.5e5, lag: 0.2, reset: 0.0 }),
                thermal: Thermal::default(),
                governor: None,
            },
            450.0,
            false,
        ),
        1 => (
            EngineSpec {
                geometry: geometry(0.107, 0.124, 0.192, 17.3, 6)?,
                layout: Layout::Inline,
                fuel: Fuel::diesel(),
                timing: Timing::four_stroke(),
                air: air(0.42, turbo(0.075, 0.068, 1.3e-3, true, 0.0), 0.0, (9e-3, 3e-3, 4e-3)),
                breathing: 0.92,
                friction: ChenFlynn::diesel(),
                oil: OilGrade::sae_15w40(),
                pump: OilPump::sized(4.0e5, 2500.0 * PI / 30.0, 5.5e5),
                reciprocating: 2.4,
                balance_shafts: false,
                inertia: 1.5,
                leak: 3e-6,
                injection: Injection {
                    soc: 4.0 * PI / 180.0,
                    full: 0.150e-3,
                    smoke_lambda: 1.15,
                    ..Injection::common_rail(0.0)
                },
                spark: Spark::typical(25.0),
                boost: Some(Boost { limit: 2.9e5, band: 0.3e5, drive: 0.5e5, lag: 0.2, reset: 0.0 }),
                thermal: Thermal::default(),
                governor: None,
            },
            900.0,
            true,
        ),
        _ => (
            EngineSpec {
                geometry: geometry(0.086, 0.086, 0.145, 9.5, 4)?,
                layout: Layout::Inline,
                fuel: Fuel::petrol(95.0),
                timing: Timing::four_stroke(),
                air: air(0.16, turbo(0.045, 0.040, 3.0e-4, false, 4e-4), 2.8e-3, (3e-3, 2e-3, 1.5e-3)),
                breathing: 0.90,
                friction: ChenFlynn::petrol(),
                oil: OilGrade::sae_5w30(),
                pump: OilPump::sized(3.5e5, 3000.0 * PI / 30.0, 5.0e5),
                reciprocating: 0.9,
                balance_shafts: false,
                inertia: 0.25,
                leak: 2e-6,
                injection: Injection::common_rail(0.0),
                spark: Spark::typical(15.0),
                boost: Some(Boost { limit: 1.3e5, band: 0.1e5, drive: 1.0e5, lag: 0.2, reset: 0.0 }),
                thermal: Thermal::default(),
                governor: None,
            },
            200.0,
            false,
        ),
    };
    let governor = Governor::placed(set, 0.04, spec.inertia, peak, 6.0);
    Ok((EngineSpec { governor: Some(governor), ..spec }, set, share * peak, line))
}

struct Unit {
    engine: Engine,
    theta: f64,
    omega: f64,
    load: f64,
    target: f64,
    line: Option<(Aftertreatment, Treated)>,
}

impl Unit {
    fn step(&mut self) {
        let out = self.engine.step(&Inputs::warm(self.theta, self.omega, DT, 0.0));
        if let Some((line, state)) = &mut self.line {
            line.step(state, &out.emissions, 101_325.0, 293.15, DT);
        }
        // The shaft, implicit in the engine's damping.
        let j = self.engine.spec.inertia;
        self.omega = (j * self.omega + DT * (out.torque - self.load)) / (j + DT * out.damping);
        self.theta += self.omega * DT;
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(1);
    let count: u32 = args.next().map_or(Ok(1000), |a| a.parse())?;
    let seconds: u32 = args.next().map_or(Ok(4), |a| a.parse())?;
    let mut units = Vec::new();
    for k in 0..count {
        let (spec, set, load, line) = fleet(k)?;
        let engine = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).map_err(|e| format!("{e:?}"))?;
        let line = line.then(|| {
            let after = Aftertreatment {
                doc: Some(Doc { capacity: 4e3, light_off: 473.0, width: 15.0 }),
                dpf: Some(Dpf::sized(0.012, 0.9)),
                scr: Some(Scr { efficiency: 0.95 }),
                silencer: 3e3,
            };
            (after, Treated::at(363.15))
        });
        units.push(Unit { engine, theta: 0.0, omega: set, load: 0.0, target: load, line });
    }
    // Four seconds' warm-up, untimed, with the loads ramped in over the first three.
    for k in 0..960_u32 {
        let ramp = (f64::from(k) / 720.0).min(1.0);
        for u in &mut units {
            u.load = ramp * u.target;
            u.step();
        }
    }
    let steps = 240 * seconds;
    let (mut worst, start) = (0.0_f64, Instant::now());
    for _ in 0..steps {
        let t = Instant::now();
        units.iter_mut().for_each(Unit::step);
        worst = worst.max(t.elapsed().as_secs_f64());
    }
    let total = start.elapsed().as_secs_f64();
    let per = total * 1e6 / (f64::from(steps) * f64::from(count.max(1)));
    let running = units.iter().filter(|u| u.omega > 0.5 * 1200.0 * PI / 30.0).count();
    println!(
        "{count} engines, {steps} steps at 240 Hz on one thread: {per:.2} µs per engine per step (design {BUDGET} µs, \
         {:.1}×); the fleet's step {:.2} ms on average, {:.2} ms at worst; {running} of {count} running",
        per / BUDGET,
        total * 1e3 / f64::from(steps),
        worst * 1e3
    );
    Ok(())
}
