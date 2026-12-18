//! WTH-13 (`weather-precip.md` §6.1): fresh snow at −15, −5 and 0 °C weighs 67.92 + 51.25 e^(T/2.59) = 68.08, 75.36
//! and 119.17 kg/m³ (the design's 68.1, 75.4 and 119.2, 0.5 %); 200 W/m² into a pack at 0 °C melts
//! 200 × 3600 / 334 000 = 2.156 mm of water an hour.

use kn_units::WattsPerSquareMeter;
use kn_units::{Kelvin, KilogramsPerSquareMeter, KilogramsPerSquareMeterSecond, Seconds};

use super::{Snowpack, fresh_density};
use crate::ice::FREEZING;

#[test]
fn wth_13a_fresh_snow_density() {
    for (celsius, density) in [(-15.0, 68.1), (-5.0, 75.4), (0.0, 119.2)] {
        let fresh = fresh_density(Kelvin::new(FREEZING + celsius).unwrap()).value();
        assert!((fresh - density).abs() / density < 0.005, "{celsius} °C: {fresh}");
    }
}

#[test]
fn wth_13b_snowmelt_under_200_watts() {
    let mut pack = Snowpack { water: KilogramsPerSquareMeter::new(50.0), ..Snowpack::default() };
    let melted = pack.melt(WattsPerSquareMeter::new(200.0), Seconds::new(3600.0)).value();
    assert!((melted - 2.156).abs() / 2.156 < 0.005, "{melted}");
}

/// A cold pack first takes its cold content: 50 kg/m² at −4 °C holds 2100 × 50 × 4 = 420 kJ/m², which 200 W/m² supply
/// in 2100 s, so an hour melts (3600 − 2100) × 200 / 334 000 = 0.898 kg/m².
#[test]
fn cold_content_comes_first() {
    let mut pack = Snowpack {
        water: KilogramsPerSquareMeter::new(50.0),
        temperature: Kelvin::new(FREEZING - 4.0).unwrap(),
        ..Snowpack::default()
    };
    let melted = pack.melt(WattsPerSquareMeter::new(200.0), Seconds::new(3600.0)).value();
    assert!((melted - 0.898_2).abs() < 1e-3, "{melted}");
}

/// Ten centimetres of −5 °C powder (7.5 kg/m² at 75.36 kg/m³) under half its weight, σ = 36.77 Pa: Anderson's law
/// dρ/dt = ρ σ / (3.7 × 10⁶ e^(0.405 + 0.018 ρ)), integrated by hand in one-second steps over a day, reaches
/// 86.16 kg/m³.
#[test]
fn powder_settles_over_a_day() {
    let mut pack = Snowpack::default();
    pack.fall(
        KilogramsPerSquareMeterSecond::new(7.5 / 3600.0),
        Kelvin::new(FREEZING - 5.0).unwrap(),
        Seconds::new(3600.0),
    );
    assert!((pack.depth().value() - 0.0995).abs() < 1e-3, "{}", pack.depth().value());
    pack.settle(Seconds::new(86_400.0));
    let density = pack.density.value();
    assert!((density - 86.16).abs() / 86.16 < 0.005, "{density}");
}
