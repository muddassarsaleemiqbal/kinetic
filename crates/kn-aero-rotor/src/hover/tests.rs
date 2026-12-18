use kn_aero_surface::Section;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Radians, RadiansPerSecond};

use crate::{Axial, Blade, MEASURED_SLOPE, Twist};

/// NACA 0012 for a rotor: `a₀` 0.1 per degree and `c_l,max` 1.4 (Abbott and von Doenhoff 1959, appendix IV, at a
/// Reynolds number of about 3 × 10⁶), with Leishman's (2006 §3.3) constant `C_d0` = 0.01 for a rotor blade.
fn naca_0012() -> Section {
    Section {
        lift_slope: 5.73,
        zero_lift: Radians::new(0.0),
        lift_max: 1.4,
        lift_min: -1.4,
        drag_min: 0.01,
        drag_lift: 0.0,
        moment: 0.0,
        thickness: 0.12,
        aspect: 1.0e3,
    }
}

fn sea_level(speed: f64, collective: f64) -> Axial {
    Axial {
        density: KilogramsPerCubicMeter::new(1.225),
        sound: MetersPerSecond::new(340.3),
        speed: RadiansPerSecond::new(speed),
        climb: MetersPerSecond::new(0.0),
        collective: Radians::new(collective),
    }
}

#[test]
fn ideal_twist_matches_uniform_inflow_by_hand() {
    // σ = 0.05, a = 2π, C_d0 = 0.01, θ_tip = 0.05, r₀ = 0.15. So many blades that Prandtl's loss is 1 everywhere a
    // station sits, at the same solidity. By hand (small angles), 4λ² = (σa/2)(θ_t − λ) gives λ = 0.028 834;
    // C_T = 2λ²(1 − r₀²) = 0.001 625 1 and C_P = λ C_T + σ C_d0 (1 − r₀⁴)/8 = 0.000 109 32.
    let count = 2_000;
    let blade = Blade {
        radius: Meters::new(1.0),
        chord: Meters::new(0.05 * core::f64::consts::PI / f64::from(count)),
        count,
        root: 0.15,
        twist: Twist::Ideal,
        section: Section { lift_max: 9.0, lift_min: -9.0, ..Section::thin(0.01) },
        slope: 1.0,
    };
    let flight = Axial { sound: MetersPerSecond::new(1.0e9), ..sea_level(10.0, 0.05 / 0.75) };
    let hover = blade.axial(&flight);
    let (sigma_a, theta) = (0.05 * 2.0 * core::f64::consts::PI, 0.05);
    let lambda = 0.5 * (-sigma_a / 8.0 + ((sigma_a / 8.0).powi(2) + 4.0 * sigma_a / 8.0 * theta).sqrt());
    let thrust = 2.0 * lambda * lambda * (1.0 - 0.15 * 0.15);
    let power = lambda * thrust + 0.05 * 0.01 / 8.0 * (1.0 - 0.15_f64.powi(4));
    // The hand calculation takes cos φ = 1 and U = r; at φ up to 0.14 rad that is good to a few parts in a thousand.
    assert!((hover.thrust_coefficient / thrust - 1.0).abs() < 5e-3, "{} {thrust}", hover.thrust_coefficient);
    assert!((hover.power_coefficient / power - 1.0).abs() < 5e-3, "{} {power}", hover.power_coefficient);
}

#[test]
fn aero_04_a_light_helicopter_hovers() {
    // 620 kg (6,080 N), two blades of R 3.85 m and c 0.18 m, −8° twist, 55.5 rad/s, sea level. Ideal power by hand:
    // v_h = √(T / 2ρA) = 7.300 m/s and P_i = T v_h = 44.38 kW. §7.1: hover power 66–78 kW, figure of merit 0.58–0.68.
    // The kernel trims at 9.0° with 69.2 kW, figure of merit 0.641.
    let blade = Blade {
        radius: Meters::new(3.85),
        chord: Meters::new(0.18),
        count: 2,
        root: 0.15,
        twist: Twist::Linear(Radians::new(-8.0_f64.to_radians())),
        section: naca_0012(),
        slope: MEASURED_SLOPE,
    };
    let (collective, hover) = blade.trim(&sea_level(55.5, 0.0), Newtons::new(6_080.0)).unwrap();
    assert!((hover.thrust.value() - 6_080.0).abs() < 1e-6, "{:?}", hover.thrust);
    let ideal = 6_080.0 * (6_080.0 / (2.0 * 1.225 * blade.disc())).sqrt();
    assert!((ideal - 44_380.0).abs() < 10.0, "{ideal}");
    let power = hover.power.value();
    assert!((66_000.0..=78_000.0).contains(&power), "{power} W at {} deg", collective.value().to_degrees());
    let merit = hover.figure_of_merit();
    assert!((0.58..=0.68).contains(&merit), "{merit}");
    assert!((merit - ideal / power).abs() < 1e-9, "{merit} {}", ideal / power);
    assert!((hover.torque.value() * 55.5 - power).abs() < 1e-6 * power);
}

#[test]
fn aero_04b_caradonna_and_tung_measured_thrust() {
    // Caradonna and Tung (NASA TM-81232, 1981): two untwisted NACA 0012 blades, R 1.143 m, c 0.1905 m, 1,250 rpm
    // (tip Mach 0.44). Measured C_T 0.00459 at 8° and 0.00796 at 12°; §7.1 asks ±10 % after the 3-D correction.
    // The kernel gives +3.6 % and +1.6 %; without the correction it is +27 % at both.
    let blade = Blade {
        radius: Meters::new(1.143),
        chord: Meters::new(0.1905),
        count: 2,
        root: 0.15,
        twist: Twist::Linear(Radians::new(0.0)),
        section: naca_0012(),
        slope: MEASURED_SLOPE,
    };
    let speed = 1_250.0 * 2.0 * core::f64::consts::PI / 60.0;
    for (degrees, measured) in [(8.0_f64, 0.004_59), (12.0, 0.007_96)] {
        let hover = blade.axial(&sea_level(speed, degrees.to_radians()));
        let error = hover.thrust_coefficient / measured - 1.0;
        assert!(error.abs() < 0.10, "{degrees} deg: C_T {} ({:+.1} %)", hover.thrust_coefficient, error * 100.0);
    }
}
