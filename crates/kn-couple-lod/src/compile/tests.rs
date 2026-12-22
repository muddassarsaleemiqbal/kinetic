//! LOD-13 (`lod-systems.md` §6), on a dynamometer: the far engine's compiled map against the engine's own model.

mod screw;
mod shape;
mod smoke;

use core::f64::consts::PI;

use kn_engine::air::{AirPath, Compressor, Rotor, Turbine, Turbo};
use kn_engine::combustion::Timing;
use kn_engine::engine::{Boost, Engine, EngineSpec, Injection, Inputs, Spark, Thermal};
use kn_engine::friction::{ChenFlynn, OilGrade, OilPump};
use kn_engine::spec::{Cycle, Fuel, Geometry, Layout};
use kn_units::{KilogramsPerCubicMeter, Meters, NewtonMeters, RadiansPerSecond, Seconds};

use super::engine::full_rack;
use super::{EngineSweep, engine_at, engine_map};

const DT: f64 = 1.0 / 240.0;

/// MECH-05's 4.5 L turbocharged, charge-cooled four (108 × 123 mm; `kn-engine`'s `four_five`, as `kn-stress` builds
/// it), with no governor: its rack is the demand.
fn four_five() -> EngineSpec {
    let geometry =
        Geometry::new(Meters::new(0.108), Meters::new(0.123), Meters::new(0.203), 17.0, 4, Cycle::FourStroke).unwrap();
    let rated: f64 = 0.17;
    EngineSpec {
        geometry,
        layout: Layout::Inline,
        fuel: Fuel::diesel(),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 2500.0 / kn_math::det::pow(rated, 1.75),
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

fn rpm(n: f64) -> f64 {
    n * PI / 30.0
}

/// The map of MECH-05's engine, 800 to 2,400 rpm, six speeds and eleven rack settings each held 3 s and measured
/// 2 s.
/// Its most torque at 2,200 rpm is at least MECH-05's 450 N·m, and its fuel there gives MECH-05's 215 g/kWh ± 3 %
/// (the engine's own published-class figure). Then a five-minute haul on the dynamometer: the full engine follows a
/// climb's speed and torque (1,400 to 2,200 rpm, 200 to 430 N·m, its rack trimmed to the torque as `kn-engine`'s
/// dyno trims it), and the map, read every step at the full engine's speed and its brake torque's mean over the
/// last cycles (0.2 s; a far engine has no crank pulses, and read at the pulsing torque the map clips its peaks and
/// burns 13 % too little), burns the same fuel within LOD-13's 1.5 %. And at the light loads a car cruises at, where the map
/// lies between the speeds swept and just over its first rack setting, it reads within 0.5 % of what the engine burns once
/// its walls are warm.
#[test]
fn a_far_engines_map_burns_what_the_engine_burns() {
    let spec = four_five();
    let sweep = EngineSweep {
        speeds: (RadiansPerSecond::new(rpm(800.0)), RadiansPerSecond::new(rpm(2_400.0))),
        at: 6,
        racks: 11,
        loads: 11,
        hold: (3.0, 2.0),
    };
    let start = std::time::Instant::now();
    let map = engine_map(&spec, &sweep).unwrap();
    let compiled = start.elapsed();
    let w = RadiansPerSecond::new(rpm(2_200.0));
    let most = map.most(w).value();
    let bsfc = map.fuel(w, NewtonMeters::new(450.0)).value() * 3.6e9 / (450.0 * w.value());
    println!(
        "compiled in {:.0} ms; at 2,200 rpm most {most:.0} N·m, {bsfc:.1} g/kWh at 450 N·m",
        compiled.as_secs_f64() * 1e3
    );
    assert!(most >= 450.0, "most torque {most} N·m");
    assert!((bsfc - 215.0).abs() <= 0.03 * 215.0, "{bsfc} g/kWh");
    // The haul.
    let mut e = Engine::new(spec.clone(), 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let (mut theta, mut rack, mut mean, mut mapped) = (0.0, 0.3_f64, 0.0, 0.0);
    let steps = 300 * 240;
    for k in 0..steps {
        let t = f64::from(k) * DT;
        let (n, target) = if t < 60.0 {
            (1_400.0 + 800.0 * t / 60.0, 300.0)
        } else if t < 240.0 {
            (2_200.0 - 400.0 * (t - 60.0) / 180.0, 430.0)
        } else {
            (1_800.0, 200.0)
        };
        let omega = rpm(n);
        let out = e.step(&Inputs::warm(theta, omega, DT, rack));
        theta += omega * DT;
        let brake = out.torque - out.damping * omega;
        mean += (brake - mean) * DT / 0.2;
        rack = (rack + 3.0 * (target - mean) / 450.0 * DT).clamp(0.0, 1.0);
        // The far tiers have no crank pulses: the map is read at the mean torque over the last cycles.
        mapped += map.fuel(RadiansPerSecond::new(omega), NewtonMeters::new(mean.max(0.0))).value() * DT;
    }
    let full = e.books.fuel;
    println!("the haul: {full:.4} kg in the engine, {mapped:.4} kg from its map");
    assert!((mapped - full).abs() <= 0.015 * full, "map {mapped} kg against {full} kg");
    for (n, torque) in [(1_000.0, 30.0), (1_280.0, 40.0), (1_600.0, 120.0)] {
        let w = RadiansPerSecond::new(rpm(n));
        let run = engine_at(&spec, w, NewtonMeters::new(torque), Seconds::new(20.0)).unwrap();
        let (gave, burnt) = run.clone().hold(w.value(), 200.0);
        let read = map.fuel(w, NewtonMeters::new(gave)).value();
        println!("{n} rpm, {gave:.1} N·m: {:.4} g/s, off by {:+.2} %", burnt * 1e3, 100.0 * (read / burnt - 1.0));
        assert!((read / burnt - 1.0).abs() < 5e-3, "{read} kg/s against {burnt} at {n} rpm");
    }
}

/// The most torque a map gives at 1,500 m, halfway to the thin air it was swept in, is the engine's own there within 2 %:
/// MECH-05's engine, whose turbocharger makes up the height at 1,600 rpm and not at 1,100, and the same engine with its
/// turbocharger off, which loses an eighth of its power or more.
#[test]
fn a_far_engine_loses_in_thin_air_what_the_near_one_does() {
    let mut bare = four_five();
    (bare.air.turbo, bare.boost, bare.air.tailpipe) = (None, None, 3e-3);
    let (low, high) = (RadiansPerSecond::new(rpm(1_100.0)), RadiansPerSecond::new(rpm(1_600.0)));
    let sweep = EngineSweep { speeds: (low, high), at: 2, racks: 5, loads: 5, hold: (3.0, 2.0) };
    let pass = (84_556.0, 278.4);
    let air = KilogramsPerCubicMeter::new(pass.0 / (287.053 * pass.1));
    for (spec, own) in [(four_five(), false), (bare, true)] {
        let map = engine_map(&spec, &sweep).unwrap();
        for w in [low, high] {
            let near = full_rack(&spec, w.value(), &sweep, pass).unwrap();
            let (far, sea) = (map.most_in(w, air).value(), map.most(w).value());
            println!("{:.0} rad/s: near {near:.1}, far {far:.1}, at sea level {sea:.1} N·m", w.value());
            assert!((far / near - 1.0).abs() < 0.02, "{far} against {near}");
            assert!(!own || near < 0.88 * sea, "{near} of {sea}");
        }
    }
}
