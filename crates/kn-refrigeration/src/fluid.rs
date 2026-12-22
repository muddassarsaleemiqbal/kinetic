//! R-134a (1,1,1,2-tetrafluoroethane) as a wet vapour: closed forms fitted to the saturation table of Y. A. Çengel and M. A. Boles,
//! *Thermodynamics*, 8th ed., table A-11, between −20 and 60 °C: its pressure within 0.2 %, its vapour's density within 0.4 %, its liquid's
//! enthalpy within 0.3 kJ/kg and its heat of evaporation within 2 %.
//!
//! The vapour over its boiling point is taken as a gas of one heat, and its compression as a polytrope: their example 11-1 (0.14 to
//! 0.8 MPa) is this module's test.

use kn_math::det;
use kn_units::{Kelvin, Pascals};

/// Its gas constant, J/(kg·K), its critical temperature, K, and pressure, Pa.
const R: f64 = 81.49;
const CRITICAL: (f64, f64) = (374.21, 4.059_3e6);
/// `ln p = A − B / (T − C)`.
const BOILS: [f64; 3] = [21.542_27, 2_213.523_7, 26.0];
/// The heat of its vapour, J/(kg·K), near 0 to 60 °C.
pub const VAPOUR: f64 = 950.0;
/// The exponent its vapour is squeezed along without heat, `p vᵏ`.
pub const SQUEEZES: f64 = 1.07;
/// What it takes to boil at 0 °C, J/kg, and how that falls towards the critical point (Watson's rule).
const LATENT: (f64, f64) = (198.6e3, 0.375);

/// The pressure it boils at, at `t`.
#[must_use]
pub fn pressure(t: Kelvin) -> Pascals {
    let [a, b, c] = BOILS;
    Pascals::new(det::exp(a - b / (t.value().min(CRITICAL.0) - c)))
}

/// Where it boils under `p`, K.
#[must_use]
pub fn boils(p: Pascals) -> f64 {
    let [a, b, c] = BOILS;
    c + b / (a - det::ln(p.value().max(1.0)))
}

/// Its vapour's density as it boils at `t`, kg/m³.
#[must_use]
pub fn vapour(t: Kelvin) -> f64 {
    let p = pressure(t).value();
    let x = p / CRITICAL.1;
    p / ((1.0 - 0.027_48 - x * (0.847_2 - 0.512_9 * x)) * R * t.value())
}

/// Its liquid's density at `t`, kg/m³.
#[must_use]
pub fn liquid(t: Kelvin) -> f64 {
    let c = t.value() - 273.15;
    1_296.5 - c * (3.295_4 + 0.012_49 * c)
}

/// Its liquid's enthalpy at `t`, J/kg, from the table's zero.
#[must_use]
pub fn settled(t: Kelvin) -> f64 {
    let c = t.value() - 273.15;
    51.66e3 + c * (1_342.6 + 1.953_6 * c)
}

/// What it takes to boil at `t`, J/kg.
#[must_use]
pub fn latent(t: Kelvin) -> f64 {
    let (critical, _) = CRITICAL;
    LATENT.0 * det::pow(((critical - t.value()) / (critical - 273.15)).max(0.0), LATENT.1)
}

/// The least work that squeezes a kilogram of vapour of `density` kg/m³ from `from` to `to`, J.
#[must_use]
pub fn work(from: Pascals, density: f64, to: Pascals) -> f64 {
    let share = (SQUEEZES - 1.0) / SQUEEZES;
    let ratio = (to.value() / from.value()).max(1.0);
    from.value() / density / share * (det::pow(ratio, share) - 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Çengel & Boles, example 11-1: vapour sucked in as it boils at 0.14 MPa, squeezed without loss to 0.8 MPa and settled there: 143.7 kJ/kg
    /// taken in for 36.2 kJ/kg of work, 3.97 times as much.
    #[test]
    fn an_ideal_cycle_is_the_textbooks() {
        let at = |p: f64| Kelvin::new(boils(Pascals::new(p))).unwrap();
        let (cold, hot) = (at(0.14e6), at(0.8e6));
        assert!((cold.value() - 254.38).abs() < 0.2 && (hot.value() - 304.46).abs() < 0.2, "{cold:?} {hot:?}");
        let takes = settled(cold) + latent(cold) - settled(hot);
        let costs = work(Pascals::new(0.14e6), vapour(cold), Pascals::new(0.8e6));
        assert!((takes / 143.7e3 - 1.0).abs() < 0.01 && (costs / 36.2e3 - 1.0).abs() < 0.02, "{takes} J for {costs}");
    }
}
