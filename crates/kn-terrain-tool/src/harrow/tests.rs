//! A 3 m harrow against one measured in a field.

use kn_units::{KilogramsPerCubicMeter, Pascals, PascalsPerMeter, Radians};

use super::*;

/// A silt loam at `density`, kg/m³, with cohesion `c`, Pa, under tines `depth` deep.
fn soil(density: f64, c: f64, depth: f64) -> Tool {
    Tool {
        rake: Radians::new(core::f64::consts::FRAC_PI_2),
        depth: Meters::new(depth),
        slope: Radians::new(0.0),
        width: Meters::new(0.0),
        crescents: true,
        unit_weight: PascalsPerMeter::new(density * 9.81),
        cohesion: Pascals::new(c),
        friction: Radians::new(28.0_f64.to_radians()),
        tool_friction: Radians::new(15.0_f64.to_radians()),
        adhesion: Pascals::new(0.0),
        surcharge: Pascals::new(0.0),
        heaped: Newtons::new(0.0),
        density: KilogramsPerCubicMeter::new(density),
        speed: MetersPerSecond::new(0.0),
    }
}

/// Balsari, Biglia, Comba, Sacco, Alcatrão, Varani, Mattetti, Barge, Tortia, Manzone, Gay and Ricauda Aimonino, "Performance analysis of a tractor – power harrow system under
/// different working conditions", *Biosystems Engineering* 202 (2021) 28–41, their Table 4, site A: a 3 m harrow of 12 rotors in silt loam at 12 km/h, its torque at the tractor's 1,000 rpm PTO.
/// With loam's own strength here (5 kPa, 28°) and nothing fitted, all four within a tenth; slower and deeper, by their text, 15 cm at 9 km/h took up to 620 N·m, within a quarter.
#[test]
fn it_takes_what_a_measured_one_takes() {
    let pto = 1000.0 * TAU / 60.0;
    for (rpm, depth, kmh, (seen, near), whole) in [
        (285.0, 0.065, 12.0, (108.0, 0.1), 7.5e3),
        (285.0, 0.103, 12.0, (205.0, 0.1), 9.5e3),
        (411.0, 0.065, 12.0, (201.0, 0.1), 7.1e3),
        (411.0, 0.103, 12.0, (392.0, 0.1), 10.3e3),
        (411.0, 0.139, 9.0, (620.0, 0.25), 1.2e4),
    ] {
        let omega = RadiansPerSecond::new(rpm * TAU / 60.0);
        let (standing, loose) = (soil(1450.0, 5.0e3, depth), soil(1200.0, 0.0, depth));
        let s = Rotors::THREE_METRES.stir(&standing, &loose, omega, MetersPerSecond::new(kmh / 3.6));
        let torque = s.power.value() / pto;
        println!("{rpm} rpm, {depth} m, {kmh} km/h: {torque:.0} N·m by {seen}, draft {:.0} N", s.draft.value());
        assert!((torque / seen - 1.0).abs() < near);
        // Its rotors are a part of what the whole machine was pulled with, its board and its roller the rest.
        assert!((0.25..0.65).contains(&(s.draft.value() / whole)));
    }
}

/// Raised, stopped or with no tines it takes nothing; standing still and turning it only stirs what it has broken.
#[test]
fn standing_still_it_stirs_loose_soil() {
    let (standing, loose) = (soil(1450.0, 5.0e3, 0.1), soil(1200.0, 0.0, 0.1));
    let at = |w: f64, v: f64| {
        Rotors::THREE_METRES.stir(&standing, &loose, RadiansPerSecond::new(w), MetersPerSecond::new(v))
    };
    assert_eq!(at(0.0, 2.0), Stirred::default());
    let broken = Rotors::THREE_METRES.stir(&loose, &loose, RadiansPerSecond::new(30.0), MetersPerSecond::new(0.0));
    let still = at(30.0, 0.0);
    assert!((still.torque.value() / broken.torque.value() - 1.0).abs() < 1e-12 && still.draft.value().abs() < 1e-6);
    assert!(at(30.0, 3.0).torque.value() > 1.2 * still.torque.value());
}
