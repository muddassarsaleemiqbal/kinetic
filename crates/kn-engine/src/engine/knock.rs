//! ENG-03: the knock-limited spark advance of a boosted petrol four at full load on 87 and 98 RON, and the ECU's
//! knock control.

use core::f64::consts::PI;

use kn_units::Meters;

use super::*;
use crate::air::{AirPath, Compressor, Rotor, Turbine, Turbo};
use crate::combustion::Timing;
use crate::friction::{ChenFlynn, OilGrade, OilPump};
use crate::spec::{Cycle, Fuel, Geometry, Layout};

/// The dyno's step, s.
const DT: f64 = 1.0 / 240.0;

/// A 2.0 L turbocharged, charge-cooled, port-injected petrol four (86 × 86 mm, `r_c` 9.5) at `advance` (degrees
/// before TDC) on `ron`.
pub(super) fn petrol(ron: f64, advance: f64, control: bool, limit: f64) -> EngineSpec {
    let geometry =
        Geometry::new(Meters::new(0.086), Meters::new(0.086), Meters::new(0.145), 9.5, 4, Cycle::FourStroke).unwrap();
    let rated = 0.16;
    EngineSpec {
        geometry,
        layout: Layout::Inline,
        fuel: Fuel::petrol(ron),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 2500.0 / kn_math::det::pow(rated, 1.75),
            blower: None,
            turbo: Some(Turbo {
                compressor: Compressor::typical(0.045),
                turbine: Turbine {
                    diameter: 0.040,
                    area: 3.0e-4,
                    variable: false,
                    wastegate: 4.0e-4,
                    eta_max: 0.70,
                    bsr_best: 0.7,
                },
                rotor: Rotor::scaled(0.045),
            }),
            intercooler: 0.75,
            intercooler_loss: 8e3 / (rated * rated),
            throttle: 2.8e-3,
            idle: 1.0e-5,
            egr: 0.0,
            egr_cooler: 0.0,
            boost_volume: 3e-3,
            intake_volume: 2e-3,
            exhaust_volume: 1.5e-3,
            tailpipe: 0.0,
        },
        breathing: 0.90,
        tuning: None,
        friction: ChenFlynn::petrol(),
        oil: OilGrade::sae_5w30(),
        pump: OilPump::sized(3.5e5, 3000.0 * PI / 30.0, 5.0e5),
        reciprocating: 0.9,
        balance_shafts: false,
        inertia: 0.25,
        leak: 2e-6,
        injection: Injection::common_rail(0.0),
        spark: Spark { knock_control: control, ..Spark::typical(advance) },
        boost: Some(Boost { limit, band: 0.1e5, drive: 1.0e5, lag: 0.2, reset: 0.0 }),
        thermal: Thermal::default(),
        governor: None,
    }
}

/// Full throttle at `rpm` held by the dyno for `settle` s, then `measure` s: the share of cycles that knocked while
/// measuring, the brake torque, N·m, and the engine.
fn wot(spec: EngineSpec, rpm: f64, settle: u32, measure: u32) -> (f64, f64, Engine) {
    wot_on(spec, rpm, (settle, measure), 293.15)
}

/// [`wot`] on a day of `day` K.
fn wot_on(spec: EngineSpec, rpm: f64, (settle, measure): (u32, u32), day: f64) -> (f64, f64, Engine) {
    let omega = rpm * PI / 30.0;
    let mut e = Engine::new(spec, 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let mut theta = 0.0;
    let (steps, start) = (240 * (settle + measure), 240 * settle);
    let (mut cycles, mut knocks, mut torque) = (0, 0, 0.0);
    for k in 0..steps {
        let mut i = Inputs::warm(theta, omega, DT, 1.0);
        i.t_ambient = day;
        let out = e.step(&i);
        theta += omega * DT;
        if k == start {
            (cycles, knocks) = (e.books.cycles, e.books.knocks);
        }
        if k >= start {
            torque += (out.torque - out.damping * omega) / f64::from(steps - start);
        }
    }
    let n = e.books.cycles - cycles;
    let share = f64::from(u32::try_from(e.books.knocks - knocks).unwrap()) / f64::from(u32::try_from(n).unwrap());
    (share, torque, e)
}

/// The dyno's speed, rpm, and the boost limit, Pa: a boosted full-load point where both fuels have a knock limit.
const RPM: f64 = 3500.0;
const LIMIT: f64 = 1.3e5;

/// The knock-limited spark advance on `ron`, degrees before TDC: the most advanced setting, on a 0.5° grid from
/// 15° after TDC, at which no cycle knocks in a measured second.
fn klsa(ron: f64) -> f64 {
    let mut last = f64::NAN;
    for k in 0..80_u32 {
        let advance = -15.0 + 0.5 * f64::from(k);
        let (share, _, _) = wot(petrol(ron, advance, false, LIMIT), RPM, 4, 1);
        if share > 0.0 {
            break;
        }
        last = advance;
    }
    last
}

#[test]
fn eng_03_eighty_seven_ron_knocks_six_degrees_earlier_than_ninety_eight() {
    let (low, high) = (klsa(87.0), klsa(98.0));
    let (_, mbt, e) = wot(petrol(98.0, 20.0, false, LIMIT), RPM, 4, 1);
    let (_, at_low, _) = wot(petrol(87.0, low, false, LIMIT), RPM, 4, 1);
    let (_, at_high, _) = wot(petrol(98.0, high, false, LIMIT), RPM, 4, 1);
    println!(
        "{RPM} rpm, {:.2} bar: KLSA {low:+.1}° on 87 RON ({at_low:.0} N·m), {high:+.1}° on 98 RON ({at_high:.0} N·m); \
         20° (about MBT) gives {mbt:.0} N·m",
        e.air.p_boost / 1e5
    );
    assert!(low.is_finite() && high.is_finite() && high < 25.0, "{low} {high}");
    assert!(high - low >= 6.0, "KLSA 87 {low}°, 98 {high}°");
    assert!(at_high > at_low, "98 RON makes more torque at its limit");
}

#[test]
fn eng_03_the_ecu_retards_knock_away() {
    // 87 RON at 20° (about MBT) with the knock control on: it knocks at first, then retards to near its limit and
    // knocks only as it probes the limit.
    let (first, _, _) = wot(petrol(87.0, 20.0, true, LIMIT), RPM, 0, 1);
    let (last, torque, e) = wot(petrol(87.0, 20.0, true, LIMIT), RPM, 8, 2);
    let spark = 20.0 - e.retard * 180.0 / PI;
    let limit = klsa(87.0);
    println!(
        "knocking {:.0} % of cycles in the first second, {:.1} % in the last two; spark {spark:+.1}° \
         (KLSA {limit:+.1}°), {torque:.0} N·m",
        100.0 * first,
        100.0 * last
    );
    assert!(first > 0.1, "{first}");
    assert!(last < 0.1, "{last}");
    assert!((spark - limit).abs() < 3.0, "spark {spark}° against KLSA {limit}°");
}

/// A 1.4 l turbocharged, port-injected four (72 × 84 mm, 9.8 to 1, fixed cams) on 95 RON at 3,000 rpm and 20 bar of mean
/// effective pressure, its charge cooled to 50 °C, has half its charge burnt 33° past the top at its knock limit (Mirzaeian,
/// Politecnico di Torino, 29th cycle, p. 61). Its boost there is at most 0.8 bar over the air; its fuel's excess is not given.
#[test]
fn eng_03_a_measured_engines_knock_limit() {
    let geometry =
        Geometry::new(Meters::new(0.072), Meters::new(0.084), Meters::new(0.129), 9.8, 4, Cycle::FourStroke).unwrap();
    // The spark's advance to where half is burnt: `x = 1 − e^(−5 (θ / Δθ)³)`, 55° long.
    let half = 55.0 * kn_math::det::pow(2.0_f64.ln() / 5.0, 1.0 / 3.0);
    let mut limit = None;
    for k in 0..25_u32 {
        let advance = -20.0 + f64::from(k);
        let mut spec = EngineSpec { geometry, breathing: 1.0, ..petrol(95.0, advance, false, 1.9e5) };
        spec.air.throttle = 4.0e-3;
        let (share, torque, e) = wot_on(spec, 3000.0, (4, 1), 305.0);
        if share > 0.0 {
            break;
        }
        limit = Some((half - advance, torque * PI / geometry.swept() / 1e5, e.air.p_boost / 1e5, e.air.t_intake));
    }
    let (burnt, bmep, boost, charge) = limit.unwrap();
    println!("half burnt {burnt:.1}° past the top at {bmep:.1} bar, {boost:.2} bar of boost at {charge:.0} K");
    assert!((burnt - 33.0).abs() < 2.5 && (bmep - 20.0).abs() < 1.0 && (charge - 323.0).abs() < 6.0);
}
