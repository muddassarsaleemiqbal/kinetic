use core::f64::consts::PI;

use kn_units::Meters;

use super::rig::Shaft;
use super::*;
use crate::air::{AirPath, Compressor, Rotor, Turbine, Turbo};
use crate::combustion::Timing;
use crate::friction::{ChenFlynn, OilGrade, OilPump};
use crate::governor::Governor;
use crate::spec::{Cycle, Fuel, Geometry, Layout};

const DT: f64 = 1.0 / 240.0;

/// MECH-05's 4.5 L turbocharged, charge-cooled four (108 × 123 mm, the class of John Deere's 4045).
pub fn four_five() -> EngineSpec {
    let geometry =
        Geometry::new(Meters::new(0.108), Meters::new(0.123), Meters::new(0.203), 17.0, 4, Cycle::FourStroke).unwrap();
    let rated = 0.17;
    EngineSpec {
        geometry,
        layout: Layout::Inline,
        fuel: Fuel::diesel(),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 2500.0 / rated_pow(rated),
            blower: None,
            turbo: Some(Turbo {
                compressor: Compressor::typical(0.053),
                turbine: Turbine {
                    diameter: 0.050,
                    area: 5.4e-4,
                    variable: false,
                    wastegate: 2.0e-4,
                    eta_max: 0.72,
                    bsr_best: 0.7,
                },
                rotor: Rotor::scaled(0.053),
            }),
            intercooler: 0.75,
            intercooler_loss: 8e3 / (rated * rated),
            throttle: 0.0,
            idle: 0.0,
            egr: 0.0,
            egr_cooler: 0.0,
            boost_volume: 6e-3,
            intake_volume: 2e-3,
            exhaust_volume: 3e-3,
            tailpipe: 0.0,
        },
        breathing: 0.92,
        tuning: None,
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
    }
}

fn rated_pow(flow: f64) -> f64 {
    kn_math::det::pow(flow, 1.75)
}

/// A dynamometer run's results.
pub struct Run {
    /// The engine at the end.
    pub engine: Engine,
    /// Mean brake torque over the measurement, N·m.
    pub torque: f64,
    /// Brake-specific fuel consumption over it, g/kWh.
    pub bsfc: f64,
    /// Brake work over the whole run, J.
    pub work: f64,
}

/// A dynamometer run at `rpm` with the rack trimmed to `torque` (N·m) for `settle` s, then measured for `measure` s.
pub fn dyno(spec: EngineSpec, rpm: f64, torque: f64, settle: u32, measure: u32) -> Run {
    let omega = rpm * PI / 30.0;
    let mut e = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let mut theta = 0.0;
    let mut demand: f64 = 0.3;
    let mut mean = 0.0;
    let (steps, start) = (240 * (settle + measure), 240 * settle);
    let (mut sum, mut fuel0, mut work, mut total) = (0.0, 0.0, 0.0, 0.0);
    for k in 0..steps {
        let out = e.step(&Inputs::warm(theta, omega, DT, demand));
        let brake = out.torque - out.damping * omega;
        theta += omega * DT;
        total += brake * omega * DT;
        mean += (brake - mean) * DT / 0.2;
        if k < start {
            demand = (demand + 3.0 * (torque - mean) / 450.0 * DT).clamp(0.0, 1.0);
        } else {
            if k == start {
                fuel0 = e.books.fuel;
            }
            sum += brake;
            work += brake * omega * DT;
        }
    }
    let bsfc = (e.books.fuel - fuel0) * 1e3 / (work / 3.6e6);
    Run { torque: sum / f64::from(steps - start), bsfc, work: total, engine: e }
}

#[test]
fn mech_05_the_four_point_five_litre_four_on_the_dyno() {
    // MECH-05: 450 N·m at 2,200 rpm (103.7 kW) at 215 g/kWh ±3 %; boost rising with load and speed inside the surge
    // line; the first law closed within 1 %.
    let mut boost = Vec::new();
    for (rpm, torque) in [(800.0, 20.0), (1400.0, 450.0), (2200.0, 450.0)] {
        let run = dyno(four_five(), rpm, torque, 6, 2);
        let e = &run.engine;
        let b = e.books;
        println!(
            "{rpm} rpm: {:.1} N·m, BSFC {:.1} g/kWh, boost {:.2} bar, Φ {:.3}, λ {:.2}, p_max {:.0} bar, \
             T_exh {:.0} K, turbo {:.0} rpm; of the fuel: indicated {:.3}, wall {:.3}, exhaust {:.3}, friction {:.3}",
            run.torque,
            run.bsfc,
            e.air.p_boost / 1e5,
            e.air.phi,
            e.lambda,
            e.p_max / 1e5,
            e.t_exhaust,
            e.air.omega_tc * 30.0 / PI,
            b.indicated / b.chemical,
            b.wall / b.chemical,
            b.exhaust / b.chemical,
            b.friction / b.chemical,
        );
        // The first law: the fuel's heat is the brake work, friction, the walls, blow-by, the exhaust and the unburnt.
        let out = run.work + b.friction + b.wall + b.blowby + b.exhaust + b.unburnt();
        let err = (out - b.chemical).abs() / b.chemical;
        assert!(err < 0.01, "first law off by {:.2} %", 100.0 * err);
        assert!(!e.air.surging && e.air.phi > Compressor::typical(0.053).phi_surge, "surge at {rpm} rpm");
        boost.push(e.air.p_boost);
        if rpm == 2200.0 {
            assert!((run.torque - 450.0).abs() < 4.5, "{} N·m", run.torque);
            assert!((run.bsfc - 215.0).abs() < 0.03 * 215.0, "BSFC {} g/kWh", run.bsfc);
        }
    }
    assert!(boost.windows(2).all(|w| w[1] > w[0]), "boost {boost:?}");
}

#[test]
fn the_governor_holds_its_speed_through_a_load_step() {
    // Isochronous at 1,500 rpm on the shaft's own inertia; 300 N·m thrown on at 3 s.
    let set = 1500.0 * PI / 30.0;
    let inertia = 1.6;
    let mut spec = four_five();
    spec.governor = Some(Governor::placed(set, 0.0, inertia, 600.0, 6.0));
    let mut e = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let mut shaft = Shaft { theta: 0.0, omega: set, inertia };
    let (mut low, mut last) = (f64::MAX, Vec::new());
    for k in 0..2400 {
        let load = if k >= 720 { -300.0 } else { 0.0 };
        let out = e.step(&Inputs::warm(shaft.theta, shaft.omega, DT, 0.0));
        shaft.step(&out, load, 0.0, DT);
        if k >= 720 {
            low = low.min(shaft.omega);
        }
        if k >= 2160 {
            last.push(shaft.omega);
        }
    }
    let mean = last.iter().sum::<f64>() / 240.0;
    println!(
        "dip {:.1} %, settled {:.2} % off, rack {:.2}",
        100.0 * (1.0 - low / set),
        100.0 * (mean / set - 1.0),
        e.rack
    );
    assert!((mean / set - 1.0).abs() < 0.005, "settled at {mean}");
    assert!(low > 0.85 * set, "dipped to {low}");
}
