//! The fire triangle, by its published thresholds.

use kn_units::{Joules, Kelvin};

use super::{Source, ignites};
use crate::pool::Fuel;

/// A temperature in °C.
fn c(t: f64) -> Kelvin {
    Kelvin::from_celsius(t).unwrap_or(Kelvin::STANDARD_AMBIENT)
}

/// Diesel lights on a 250 °C manifold, not on a 180 °C one; petrol needs 280 °C. A 1 mJ spark lights petrol at 20 °C
/// (above its −43 °C flash point) but not diesel at 20 °C (below its 55 °C one), and lights diesel once it is 60 °C;
/// a 0.1 mJ spark lights neither. Lightning lights both. Below 14 % oxygen nothing lights.
#[test]
fn a_fuel_lights_only_with_fuel_oxygen_and_heat_together() {
    let (diesel, petrol) = (Fuel::DIESEL, Fuel::PETROL);
    let air = 0.2095;
    assert!(ignites(&diesel, Source::Surface(c(250.0)), air));
    assert!(!ignites(&diesel, Source::Surface(c(180.0)), air));
    assert!(!ignites(&petrol, Source::Surface(c(250.0)), air));
    // In the open the vapour rises off before it is hot: a leak on a 400 °C housing smokes, on a 560 °C one it burns.
    assert!(!ignites(&diesel, Source::Dripping(c(400.0)), air) && ignites(&diesel, Source::Dripping(c(560.0)), air));
    assert!(!ignites(&petrol, Source::Dripping(c(560.0)), air));
    let spark = |mj: f64, t: f64| Source::Spark { energy: Joules::new(mj * 1e-3), fuel: c(t) };
    assert!(ignites(&petrol, spark(1.0, 20.0), air));
    assert!(!ignites(&diesel, spark(1.0, 20.0), air));
    assert!(ignites(&diesel, spark(1.0, 60.0), air));
    assert!(!ignites(&petrol, spark(0.1, 20.0), air));
    assert!(ignites(&diesel, Source::Lightning, air) && ignites(&petrol, Source::Lightning, air));
    assert!(!ignites(&petrol, Source::Lightning, 0.13));
}
