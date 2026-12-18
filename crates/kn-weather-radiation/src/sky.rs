//! The sky's longwave radiation (`weather-radiation.md` §3.1): Brutsaert (1975), *Water Resources Research* 11(5),
//! 742–744, with clouds filling the window as Crawford & Duchon (1999) do.

use kn_math::det;
use kn_units::{Kelvin, Pascals, WattsPerSquareMeter};

use crate::cloud::CloudLayer;

/// The Stefan–Boltzmann constant, W/(m²·K⁴) (CODATA 2018).
pub const STEFAN_BOLTZMANN: f64 = 5.670_374_419e-8;

/// How much each layer, low, middle and high, fills the longwave window: a warm low cloud fully, a cold high one
/// little.
const WEIGHTS: [f64; 3] = [1.0, 0.7, 0.3];

/// The clear sky's effective emissivity, 1.24 (e/T)^(1/7), e in hectopascals (Brutsaert 1975).
#[must_use]
pub fn clear_emissivity(vapour: Pascals, air: Kelvin) -> f64 {
    (1.24 * det::pow(vapour.value() / 100.0 / air.value().max(1.0), 1.0 / 7.0)).min(1.0)
}

/// The share of the longwave window three layers (low, middle, high) close, each by its weight: 1 − Π(1 − w_k c_k).
#[must_use]
pub fn cloud_share(layers: &[CloudLayer; 3]) -> f64 {
    let open = layers
        .iter()
        .zip(WEIGHTS)
        .fold(1.0, |open, (layer, weight)| open * (1.0 - weight * layer.cover.clamp(0.0, 1.0)));
    1.0 - open
}

/// The sky's emissivity with clouds closing a share `cloud` of the window: (1 − C) ε_clear + C.
#[must_use]
pub fn emissivity(clear: f64, cloud: f64) -> f64 {
    let c = cloud.clamp(0.0, 1.0);
    (1.0 - c) * clear + c
}

/// A black body's emission at `temperature`, σT⁴.
#[must_use]
pub fn black_body(temperature: Kelvin) -> WattsPerSquareMeter {
    let t = temperature.value();
    WattsPerSquareMeter::new(STEFAN_BOLTZMANN * t * t * t * t)
}

/// The longwave radiation down from a sky of emissivity `emissivity` over air at `air`: ε σ T⁴.
#[must_use]
pub fn longwave(emissivity: f64, air: Kelvin) -> WattsPerSquareMeter {
    WattsPerSquareMeter::new(emissivity * black_body(air).value())
}
