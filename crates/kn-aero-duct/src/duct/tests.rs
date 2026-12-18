//! The cooling path's tests: AERO-09's airflow half (its heat half is the coupling crate's).

use core::f64::consts::PI;

use kn_math::DVec3;
use kn_units::{Kelvin, KilogramsPerCubicMeter, Meters, NewtonMeterSecondsPerRadian, RadiansPerSecond, SquareMeters};

use crate::{Duct, Fan, ViscousClutch};

/// Air at 25 °C and sea level, `p / (R T)` = 1.18393 kg/m³.
fn air() -> KilogramsPerCubicMeter {
    KilogramsPerCubicMeter::new(101_325.0 / (287.05 * 298.15))
}

/// AERO-09's 550 mm fan.
fn fan() -> Fan {
    Fan { diameter: Meters::new(0.55), shutoff: 0.017, free_delivery: 0.06, efficiency: 0.6, windage: 0.002 }
}

/// A 0.35 m² core path whose losses put AERO-09's fan at 1.80 kg/s at 2,200 rpm: by hand,
/// `K = 2 A² ψ₀ (1 − (φ/φ_max)²) / (φ² D⁴)` with `φ = ṁ / (ρ ω D³) = 0.0396651`, so `K = 16.28653`.
fn path() -> Duct {
    Duct { area: SquareMeters::new(0.35), losses: 16.286_531, ram: 0.6, through: DVec3::X, shutter: 1.0 }
}

/// 2,200 rpm.
fn rated() -> RadiansPerSecond {
    RadiansPerSecond::new(2_200.0 * 2.0 * PI / 60.0)
}

/// AERO-09, the airflow: at 2,200 rpm standing still the fan moves 1.80 kg/s through the path, its pressure rise
/// 181.92 Pa and its shaft torque 8.326 N·m by hand (`Q Δp / η` plus windage, over `ω`), within 1 %; at half the
/// speed the flow halves and the torque quarters, within 1 % (the affinity laws).
#[test]
fn aero_09_the_fan_and_the_affinity_laws() {
    let (duct, fan) = (path(), fan());
    let full = duct.operate(air(), DVec3::ZERO, Some(&fan), rated());
    assert!((full.mass_flow.value() / 1.80 - 1.0).abs() < 0.01, "{full:?}");
    assert!((full.fan_pressure.value() / 181.921 - 1.0).abs() < 0.01, "{full:?}");
    assert!((full.torque.value() / 8.32606 - 1.0).abs() < 0.01, "{full:?}");
    let half = duct.operate(air(), DVec3::ZERO, Some(&fan), RadiansPerSecond::new(rated().value() / 2.0));
    let flow = half.mass_flow.value() / full.mass_flow.value();
    let torque = half.torque.value() / full.torque.value();
    assert!((flow - 0.5).abs() < 0.005, "flow ratio {flow}");
    assert!((torque - 0.25).abs() < 0.0025, "torque ratio {torque}");
}

/// Ram air: at 30 m/s with the fan stopped the path flows by ram alone, by hand `Q = √(Δp_ram / a)` with the stopped
/// fan's blades in the path; it flows more with the fan turning; shutting the shutter all but stops it; and air
/// from behind gives no ram.
#[test]
fn ram_air_shutters_and_a_stopped_fan() {
    let (duct, fan) = (path(), fan());
    let wind = DVec3::new(30.0, 0.0, 0.0);
    let still = duct.operate(air(), wind, Some(&fan), RadiansPerSecond::new(0.0));
    let rho = air().value();
    let ram = 0.5 * rho * 0.6 * 900.0;
    let resist = 0.5 * rho * 16.286_531 / (0.35 * 0.35) + rho * 0.017 / (0.06 * 0.55 * 0.55_f64).powi(2);
    let by_hand = (ram / resist).sqrt();
    assert!((still.flow.value() / by_hand - 1.0).abs() < 1e-9, "{still:?} against {by_hand}");
    assert!(still.torque.value().abs() < 1e-9, "a stopped fan feels no torque: {still:?}");
    let turning = duct.operate(air(), wind, Some(&fan), rated());
    assert!(turning.flow.value() > still.flow.value());
    let shut = Duct { shutter: 0.0, ..duct }.operate(air(), wind, Some(&fan), rated());
    assert!(shut.flow.value() < 0.1 * turning.flow.value(), "{shut:?}");
    let behind = duct.operate(air(), -wind, None, RadiansPerSecond::new(0.0));
    assert!(behind.flow.value().abs() < 1e-12);
}

/// The clutch drags 10 times as much once the air past the core is above its band, nothing in between jumps, and its
/// torque is its drag times the slip.
#[test]
fn the_viscous_clutch_engages_as_the_air_warms() {
    let clutch = ViscousClutch {
        cold: NewtonMeterSecondsPerRadian::new(0.05),
        ratio: 10.0,
        engage: Kelvin::from_celsius(75.0).unwrap_or(Kelvin::STANDARD_AMBIENT),
        locked: Kelvin::from_celsius(90.0).unwrap_or(Kelvin::STANDARD_AMBIENT),
    };
    let at = |c: f64| clutch.damping(Kelvin::from_celsius(c).unwrap_or(Kelvin::STANDARD_AMBIENT)).value();
    assert!((at(40.0) - 0.05).abs() < 1e-12 && (at(95.0) - 0.5).abs() < 1e-12);
    assert!((at(82.5) - 0.275).abs() < 1e-12, "half way {}", at(82.5));
    let mut last = at(70.0);
    for k in 0..=250_u32 {
        let next = at(70.0 + f64::from(k) * 0.1);
        assert!(next >= last && next - last < 0.006, "{k}: {last} to {next}");
        last = next;
    }
    let hot = Kelvin::from_celsius(95.0).unwrap_or(Kelvin::STANDARD_AMBIENT);
    let t = clutch.torque(RadiansPerSecond::new(300.0), RadiansPerSecond::new(260.0), hot);
    assert!((t.value() - 20.0).abs() < 1e-12);
}
