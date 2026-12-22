//! The intake's air against ISO 2533 by hand, the ram by Bernoulli, and an engine breathing it at altitude.

use core::f64::consts::PI;

use kn_atmo::{Air, Cloud, SurfaceWeather};
use kn_engine::air::AirPath;
use kn_engine::combustion::Timing;
use kn_engine::engine::{Engine, EngineSpec, Injection, Inputs, Spark, Thermal};
use kn_engine::friction::{ChenFlynn, OilGrade, OilPump};
use kn_engine::spec::{Cycle, Fuel, Geometry, Layout};
use kn_math::DVec3;
use kn_units::{DeltaKelvin, Meters, MetersPerSecond, Pascals, Seconds};

use super::*;

/// Still, dry air on a day with `weather`.
fn calm(weather: SurfaceWeather, humidity: f64) -> Air<'static> {
    Air {
        weather,
        humidity,
        wind10: DVec3::ZERO,
        roughness: Meters::new(0.03),
        high_sigma: MetersPerSecond::new(0.0),
        cloud: Cloud::default(),
        shelters: &[],
        gusts: &[],
        bursts: &[],
        field: None,
        emitters: &[],
        vortices: &[],
    }
}

/// ISO 2533's troposphere by hand at geometric height `h` (m) on the standard day: `T = T₀ + L H`,
/// `p = p₀ (T/T₀)^(−g₀/(R L))`, with `H = r_E h / (r_E + h)` (ISO 2533 eq. 12 and §2.4).
fn by_hand(h: f64) -> (f64, f64) {
    let big_h = 6_356_766.0 * h / (6_356_766.0 + h);
    let t = 288.15 - 0.0065 * big_h;
    (101_325.0 * libm::pow(t / 288.15, 9.806_65 / (287.052_87 * 0.0065)), t)
}

#[test]
fn the_mouth_reads_iso_2533_at_sea_level_at_altitude_and_on_a_cold_day() {
    let up = DVec3::Y;
    for h in [0.0, 2000.0, 4500.0] {
        let a = intake_air(
            &calm(SurfaceWeather::STANDARD, 0.0),
            &IntakeMouth::still(up * h, up, Meters::new(h - 2.0)),
            Seconds::ZERO,
        );
        let (p, t) = by_hand(h);
        println!(
            "{h} m: {:.1} Pa ({p:.1} by hand), {:.3} K ({t:.3}), {:.4} kg/m³",
            a.pressure.value(),
            a.temperature.value(),
            a.density.value()
        );
        assert!((a.pressure.value() - p).abs() < 1e-6 * p, "{h} m: {} Pa against {p}", a.pressure.value());
        assert!((a.temperature.value() - t).abs() < 1e-9 * t);
        assert_eq!(a.pressure, a.static_pressure);
        assert!((a.density.value() - p / (287.052_87 * t)).abs() < 1e-6, "dry air is p / R T");
    }
    // −18 °C at sea level: the weather's offset of −33 K, the pressure the standard QNH; the troposphere's lapse then
    // runs from 255.15 K to the standard tropopause (`kn-atmo`, §1.2), 0.0035 K/m.
    let cold = SurfaceWeather { pressure_offset: Pascals::ZERO, temperature_offset: DeltaKelvin::new(-33.0) };
    let a =
        intake_air(&calm(cold, 0.6), &IntakeMouth::still(DVec3::new(0.0, 1.5, 0.0), up, Meters::ZERO), Seconds::ZERO);
    println!(
        "−18 °C day at 1.5 m: {:.2} K, {:.1} Pa, {:.4} kg/m³",
        a.temperature.value(),
        a.pressure.value(),
        a.density.value()
    );
    assert!((a.temperature.value() - (255.15 - (0.0065 - 33.0 / 11_000.0) * 1.5)).abs() < 1e-3);
    assert!(a.density.value() > 1.38, "cold air is dense: {}", a.density.value());
}

#[test]
fn a_mouth_facing_its_motion_gains_the_dynamic_pressure_it_recovers_and_one_facing_aft_none() {
    let air = calm(SurfaceWeather::STANDARD, 0.5);
    let base = IntakeMouth::still(DVec3::new(0.0, 1.0, 0.0), DVec3::X, Meters::ZERO);
    let moving = IntakeMouth { velocity: DVec3::X * 30.0, recovery: 1.0, ..base };
    let a = intake_air(&air, &moving, Seconds::ZERO);
    let q = 0.5 * a.density.value() * 30.0 * 30.0;
    println!(
        "30 m/s into the mouth: +{:.1} Pa (½ρu² {q:.1}), +{:.3} K",
        a.pressure.value() - a.static_pressure.value(),
        a.temperature.value() - intake_air(&air, &base, Seconds::ZERO).temperature.value()
    );
    assert!((a.pressure.value() - a.static_pressure.value() - q).abs() < 1e-9 * q);
    assert!((a.inflow - 30.0).abs() < 1e-12);
    // Half the recovery, half the rise; facing aft or across the motion, none.
    let half = intake_air(&air, &IntakeMouth { recovery: 0.5, ..moving }, Seconds::ZERO);
    assert!((half.pressure.value() - half.static_pressure.value() - 0.5 * q).abs() < 1e-9 * q);
    for facing in [-DVec3::X, DVec3::Z] {
        let b = intake_air(&air, &IntakeMouth { facing, ..moving }, Seconds::ZERO);
        assert_eq!(b.pressure, b.static_pressure, "facing {facing:?}");
    }
}

/// A 2.0 L naturally aspirated port-injected petrol four at `λ` 1 and wide-open throttle, no knock control (an
/// estimate of the class, as decisions §224's boosted four, without its turbocharger).
pub(crate) fn petrol_four() -> EngineSpec {
    let geometry =
        Geometry::new(Meters::new(0.086), Meters::new(0.086), Meters::new(0.145), 10.0, 4, Cycle::FourStroke).unwrap();
    EngineSpec {
        geometry,
        layout: Layout::Inline,
        fuel: Fuel::petrol(98.0),
        timing: Timing::four_stroke(),
        air: AirPath {
            filter: 0.0,
            blower: None,
            turbo: None,
            intercooler: 0.0,
            intercooler_loss: 0.0,
            throttle: 4.0e-3,
            idle: 1e-5,
            egr: 0.0,
            egr_cooler: 0.0,
            boost_volume: 2e-3,
            intake_volume: 3e-3,
            exhaust_volume: 2e-3,
            tailpipe: 4e-3,
        },
        breathing: 0.90,
        friction: ChenFlynn::petrol(),
        oil: OilGrade::sae_5w30(),
        pump: OilPump::sized(4.0e5, 300.0, 5.0e5),
        reciprocating: 0.5,
        balance_shafts: true,
        inertia: 0.25,
        leak: 3e-6,
        injection: Injection::common_rail(0.0),
        spark: Spark { knock_control: false, ..Spark::typical(25.0) },
        boost: None,
        thermal: Thermal::default(),
        governor: None,
    }
}

/// The engine held at 3,000 rpm at wide-open throttle breathing `air`'s mouth at height `h` for 6 s: the indicated
/// and brake work over the last 3 s, J.
fn full_throttle(air: &Air<'_>, h: f64) -> (f64, f64) {
    const DT: f64 = 1.0 / 240.0;
    let mouth = IntakeMouth::still(DVec3::Y * h, DVec3::Y, Meters::new(h - 1.0));
    let a = intake_air(air, &mouth, Seconds::ZERO);
    let omega = 3000.0 * PI / 30.0;
    let mut e = Engine::new(petrol_four(), 0.0, a.pressure.value(), a.temperature.value(), 363.15).unwrap();
    let (mut theta, mut brake, mut start) = (0.0, 0.0, 0.0);
    for k in 0..240 * 6 {
        let mut i = Inputs::warm(theta, omega, DT, 1.0);
        a.apply(&mut i);
        let out = e.step(&i);
        theta += omega * DT;
        if k == 240 * 3 {
            start = e.books.indicated;
        }
        if k > 240 * 3 {
            brake += (out.torque - out.damping * omega) * omega * DT;
        }
    }
    (e.books.indicated - start, brake)
}

#[test]
fn an_engine_breathing_the_mouth_at_2000_m_makes_its_work_in_proportion_to_the_air_it_traps() {
    // The model traps `η_v p_m V / (R T_m)` (decisions §222), so at the same speed and throttle its indicated work at
    // λ 1 goes with the ambient density; friction does not, so the brake work falls further. SAE J1349's correction
    // (`(p/p₀)(T₀/T)^0.5`, which carries the real engines' heat transfer in the intake) is printed beside it.
    let air = calm(SurfaceWeather::STANDARD, 0.0);
    let (i0, b0) = full_throttle(&air, 0.0);
    let (i2, b2) = full_throttle(&air, 2000.0);
    let (p, t) = by_hand(2000.0);
    let sigma = (p / t) / (101_325.0 / 288.15);
    let sae = p / 101_325.0 * libm::sqrt(288.15 / t);
    println!(
        "2,000 m against sea level: indicated {:.4}, brake {:.4}; density ratio {sigma:.4}, SAE J1349 {sae:.4}",
        i2 / i0,
        b2 / b0
    );
    assert!(((i2 / i0) / sigma - 1.0).abs() < 0.02, "indicated {} against σ {sigma}", i2 / i0);
    assert!(b2 / b0 < i2 / i0, "friction does not thin with the air");
}
