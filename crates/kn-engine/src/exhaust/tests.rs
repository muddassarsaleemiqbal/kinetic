use core::f64::consts::PI;

use kn_units::Meters;

use super::*;
use crate::air::{AirPath, Compressor, Rotor, Turbine, Turbo};
use crate::combustion::Timing;
use crate::engine::rig::Shaft;
use crate::engine::{Boost, Engine, EngineSpec, Injection, Inputs, Spark, Thermal};
use crate::friction::{ChenFlynn, OilGrade, OilPump};
use crate::governor::Governor;
use crate::spec::{Cycle, Fuel, Geometry, Layout};

const DT: f64 = 1.0 / 240.0;

/// ENG-04's 6.7 L six (107 × 124 mm, the class of Cummins' ISB6.7) with a VGT and a charge cooler.
pub fn six_seven() -> EngineSpec {
    let geometry =
        Geometry::new(Meters::new(0.107), Meters::new(0.124), Meters::new(0.192), 17.3, 6, Cycle::FourStroke).unwrap();
    let rated = 0.42;
    EngineSpec {
        geometry,
        layout: Layout::Inline,
        fuel: Fuel::diesel(),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 2500.0 / kn_math::det::pow(rated, 1.75),
            turbo: Some(Turbo {
                compressor: Compressor::typical(0.075),
                turbine: Turbine {
                    diameter: 0.068,
                    area: 1.3e-3,
                    variable: true,
                    wastegate: 0.0,
                    eta_max: 0.72,
                    bsr_best: 0.7,
                },
                rotor: Rotor::scaled(0.075),
            }),
            intercooler: 0.8,
            intercooler_loss: 10e3 / (rated * rated),
            throttle: 0.0,
            idle: 0.0,
            egr: 0.0,
            egr_cooler: 0.0,
            boost_volume: 9e-3,
            intake_volume: 3e-3,
            exhaust_volume: 4e-3,
            tailpipe: 0.0,
        },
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
    }
}

fn line() -> Aftertreatment {
    Aftertreatment {
        doc: Some(Doc { capacity: 4e3, light_off: 473.0, width: 15.0 }),
        dpf: Some(Dpf::sized(0.012, 0.9)),
        scr: Some(Scr { efficiency: 0.95 }),
        silencer: 3e3,
    }
}

/// One ENG-04 run: the governed six at 1,600 rpm on a dynamometer of `inertia` whose load rises with speed, 1,000 N·m
/// at the set speed thrown on at 6 s, with or
/// without the filter; returns the boost's 10→90 % time, the soot peak's `λ`, the soot at the end over its peak, the
/// filter's catch, its drop before and after, and the lowest speed.
fn load_step(filter: bool) -> (f64, f64, f64, f64, (f64, f64), f64) {
    let set = 1600.0 * PI / 30.0;
    let inertia = 3.0;
    let mut spec = six_seven();
    spec.governor = Some(Governor::placed(set, 0.0, inertia, 1300.0, 6.0));
    let mut e = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let after = if filter { line() } else { Aftertreatment { dpf: None, ..line() } };
    let mut s = Treated::at(600.0);
    let mut shaft = Shaft { theta: 0.0, omega: set, inertia };
    let mut trace = Vec::new();
    let mut low = set;
    let (mut in0, mut out0) = (0.0, 0.0);
    for k in 0..240 * 16 {
        let load = if k < 240 * 6 { 0.0 } else { -1000.0 / set };
        let mut i = Inputs::warm(shaft.theta, shaft.omega, DT, 0.0);
        i.back_pressure = s.back_pressure;
        let out = e.step(&i);
        after.step(&mut s, &out.emissions, 101_325.0, 293.15, DT);
        shaft.step(&out, 0.0, load, DT);
        if k == 240 * 6 - 1 {
            (in0, out0) = (s.soot_in, s.soot_out);
        }
        if k >= 240 * 6 - 1 {
            low = low.min(shaft.omega);
            trace.push((e.air.p_boost, e.lambda, out.emissions.black, s.dpf_drop));
        }
    }
    let (b0, b1) = (trace[0].0, trace.last().unwrap().0);
    let at = |f: f64| trace.iter().position(|x| x.0 >= b0 + f * (b1 - b0)).unwrap();
    let spool = f64::from(u32::try_from(at(0.9) - at(0.1)).unwrap()) * DT;
    let (peak, when) =
        trace.iter().enumerate().fold((0.0, 0), |(m, w), (j, x)| if x.2 > m { (x.2, j) } else { (m, w) });
    let end = trace.last().unwrap();
    let caught = 1.0 - (s.soot_out - out0) / (s.soot_in - in0);
    println!(
        "filter {filter}: boost {:.2} → {:.2} bar, 10→90 % in {spool:.2} s; soot peak {:.1} mg/s at λ {:.2}, end {:.2} mg/s \
         at λ {:.2}; caught {:.1} %, drop {:.1} → {:.1} kPa; lowest {:.0} rpm",
        b0 / 1e5,
        b1 / 1e5,
        peak * 1e6,
        trace[when].1,
        end.2 * 1e6,
        end.1,
        100.0 * caught,
        trace[0].3 / 1e3,
        end.3 / 1e3,
        low * 30.0 / PI,
    );
    (spool, trace[when].1, end.2 / peak, caught, (trace[0].3, end.3), low / set)
}

#[test]
fn eng_04_a_full_load_step_spools_smokes_and_the_filter_catches_it() {
    // ENG-04: 0 → 100 % load on the 6.7 L, with and without its filter. Boost 10→90 % in 1.2–2.5 s; soot peaks while
    // λ < 1.35 and then falls by more than 85 %; the filter catches at least 95 % and its drop rises.
    for filter in [true, false] {
        let (spool, lambda, left, caught, (d0, d1), _) = load_step(filter);
        assert!((1.2..=2.5).contains(&spool), "spool {spool} s");
        assert!(lambda < 1.35, "soot peaks at λ {lambda}");
        assert!(left < 0.15, "soot falls only to {left} of its peak");
        if filter {
            assert!(caught >= 0.95, "caught {caught}");
            assert!(d1 > d0, "filter drop {d0} → {d1}");
        }
    }
}

#[test]
fn the_line_lights_off_regenerates_and_its_def_freezes() {
    let after = line();
    let gas = |t: f64| Emissions {
        flow: 0.3,
        temperature: t,
        oxygen: 0.10,
        soot: 0.0,
        unburnt: 1e-4,
        nox: 1e-3,
        ..Emissions::default()
    };
    // Cold, the DOC does nothing and the SCR converts nothing; warm, both work.
    let mut cold = Treated::at(400.0);
    after.step(&mut cold, &gas(400.0), 101_325.0, 293.15, DT);
    assert!(cold.t_doc < 401.0 && cold.nox > 0.99e-3);
    let mut warm = Treated::at(650.0);
    after.step(&mut warm, &gas(650.0), 101_325.0, 293.15, DT);
    assert!(warm.t_doc > 650.0 && warm.nox < 0.1e-3 && (warm.def - 2.0 * (1e-3 - warm.nox)).abs() < 1e-12);
    // AdBlue frozen at −15 °C: no dosing.
    let mut frozen = Treated::at(650.0);
    after.step(&mut frozen, &gas(650.0), 101_325.0, 258.15, DT);
    assert!(frozen.nox > 0.99e-3 && frozen.def == 0.0);
    // A loaded filter held at 900 K (an active regeneration) burns most of its soot in ten minutes; at 500 K it keeps it.
    for (t, kept) in [(900.0, false), (500.0, true)] {
        let mut s = Treated { soot: 0.06, t_dpf: t, t_doc: t, ..Treated::default() };
        for _ in 0..240 * 600 {
            after.step(&mut s, &gas(t), 101_325.0, 293.15, DT);
            s.t_dpf = t;
        }
        println!("{t} K: {:.1} g left of 60", s.soot * 1e3);
        assert_eq!(s.soot > 0.05, kept, "{} g left at {t} K", s.soot * 1e3);
    }
}
