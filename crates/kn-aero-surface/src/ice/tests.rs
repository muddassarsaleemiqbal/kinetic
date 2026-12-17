//! The ice's tests: §7.1's AERO-10, its icing part.

use core::f64::consts::PI;

use kn_units::{Kelvin, KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds, Radians, Seconds};

use crate::{Ice, Icing, LeadingEdge, Section};

/// AERO-10's icing: 10 minutes of glaze at LWC 0.5 g/m³, −5 °C and 50 m/s on a 1 m chord, 12 % thick (leading-edge
/// radius `1.1019 (t/c)² c = 15.87 mm`, Abbott & von Doenhoff §6.4), droplets of 20 µm (a typical stratus median
/// diameter; §7.1 gives none), μ = 1.6911e-5 Pa·s (Sutherland at 268.15 K). By hand: `K = 4.1410`, `β₀ = 0.81822`,
/// growth `2.2307e-5 m/s`, 13.38 mm after 600 one-second ticks (to 0.1 %). It raises the profile drag by at least 50 %
/// (+116 %) and lowers the highest lift by 15–30 % (−16 %), §7.1's bands.
#[test]
fn aero_10_ten_minutes_of_glaze() {
    let icing = Icing {
        water: KilogramsPerCubicMeter::new(0.5e-3),
        droplet: Meters::new(20e-6),
        temperature: Kelvin::new(268.15).unwrap_or(Kelvin::ABSOLUTE_ZERO),
        viscosity: PascalSeconds::new(1.6911e-5),
    };
    let mut ice = Ice::default();
    let edge = LeadingEdge { radius: Meters::new(1.1019 * 0.12 * 0.12), height: Meters::new(0.12) };
    for _ in 0..600 {
        ice.grow(&icing, edge, MetersPerSecond::new(50.0), 50.0 / 328.3, MetersPerSecond::new(0.0), Seconds::new(1.0));
    }
    let t = ice.thickness.value();
    assert!((t / 0.013_384 - 1.0).abs() < 1e-3, "ice {t} m");
    assert!((ice.mass / (0.013_384 * 0.12 * 917.0) - 1.0).abs() < 1e-3, "ice mass {} kg/m", ice.mass);
    let clean = Section { drag_min: 0.006, lift_max: 1.6, lift_min: -1.6, ..Section::thin(0.006) };
    let iced = ice.applied(clean, Meters::new(1.0));
    let drag = |s: &Section| s.coefficients(Radians::new(0.0), 0.15).drag;
    let top = |s: &Section| {
        (0..3000_u32)
            .map(|k| s.coefficients(Radians::new(f64::from(k) * 0.01 * PI / 180.0), 0.15).lift)
            .fold(0.0, f64::max)
    };
    let rise = drag(&iced) / drag(&clean) - 1.0;
    let fall = 1.0 - top(&iced) / top(&clean);
    assert!(rise >= 0.5, "profile drag rose {rise}");
    assert!((0.15..=0.30).contains(&fall), "highest lift fell {fall}");
}

/// Above freezing (the recovery temperature included) nothing grows, and de-icing sheds what there is to nothing,
/// never below.
#[test]
fn warm_air_grows_no_ice_and_boots_shed_it() {
    let icing = Icing {
        water: KilogramsPerCubicMeter::new(0.5e-3),
        droplet: Meters::new(20e-6),
        temperature: Kelvin::new(274.0).unwrap_or(Kelvin::ABSOLUTE_ZERO),
        viscosity: PascalSeconds::new(1.72e-5),
    };
    let mut ice = Ice { thickness: Meters::new(0.002), mass: 0.2 };
    let edge = LeadingEdge { radius: Meters::new(0.016), height: Meters::new(0.12) };
    ice.grow(&icing, edge, MetersPerSecond::new(50.0), 0.15, MetersPerSecond::new(0.0), Seconds::new(60.0));
    assert!((ice.thickness.value() - 0.002).abs() < 1e-15);
    ice.grow(&icing, edge, MetersPerSecond::new(50.0), 0.15, MetersPerSecond::new(1e-4), Seconds::new(60.0));
    assert!(ice.thickness.value() == 0.0 && ice.mass >= 0.0, "{ice:?}");
}
