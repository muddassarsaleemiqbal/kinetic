//! A restriction to gas as ISO 6358-1:2013 (§5.2) rates it, by its sonic conductance `C` and critical pressure ratio
//! `b`: the law every valve in the gas domain passes air by. Upstream absolute pressure `p₁`, downstream `p₂`,
//! `r = p₂ / p₁`:
//!
//! - choked, `r ≤ b`: `ṁ = ρ₀ C p₁ √(T₀ / T₁)`;
//! - subsonic, `r > b`: the same times `√(1 − ((r − b) / (1 − b))²)`.
//!
//! The subsonic ellipse's slope is infinite at `r = 1`, where no real valve's is: at a drop of a tenth of a percent
//! the flow through a valve's passages is laminar, linear in the drop. So from `r = 0.999` (this crate's choice) the
//! flow falls linearly to nothing at `r = 1` from the ellipse's value there, which keeps the law continuous and its
//! slope finite for Newton's method.

use kn_units::{CubicMetersPerSecondPascal, Kelvin};

use super::air::{ATMOSPHERE, REFERENCE_DENSITY, REFERENCE_TEMPERATURE};

/// The pressure ratio past which the flow is taken as laminar.
const LAMINAR: f64 = 0.999;

/// An ISO 6358 restriction.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Orifice {
    conductance: f64,
    critical: f64,
    /// The temperature of the gas reaching it.
    temperature: f64,
}

impl Orifice {
    /// Of sonic conductance `conductance` and critical pressure ratio `critical`, the gas reaching it at ISO 8778's
    /// reference temperature.
    pub(crate) fn new(conductance: CubicMetersPerSecondPascal, critical: f64) -> Self {
        Self {
            conductance: conductance.value(),
            critical: critical.clamp(0.0, LAMINAR - 1e-3),
            temperature: REFERENCE_TEMPERATURE.value(),
        }
    }

    /// The temperature of the gas reaching it, upstream (the network carries no temperature).
    pub(crate) fn set_temperature(&mut self, upstream: Kelvin) {
        self.temperature = upstream.value();
    }

    /// The flow's share of its choked flow at pressure ratio `r`, and its slope in `r`.
    fn share(&self, r: f64) -> (f64, f64) {
        let b = self.critical;
        let ellipse = |r: f64| {
            let x = (r - b) / (1.0 - b);
            let s = libm::sqrt((1.0 - x * x).max(0.0));
            (s, if s > 0.0 { -x / (s * (1.0 - b)) } else { 0.0 })
        };
        if r <= b {
            (1.0, 0.0)
        } else if r <= LAMINAR {
            ellipse(r)
        } else {
            let end = ellipse(LAMINAR).0 / (1.0 - LAMINAR);
            (end * (1.0 - r).max(0.0), if r < 1.0 { -end } else { 0.0 })
        }
    }

    /// The flow from upstream absolute pressure `p1` to downstream `p2`, and its slopes in each.
    fn forward(&self, p1: f64, p2: f64) -> (f64, f64, f64) {
        if p1 <= 0.0 {
            return (0.0, 0.0, 0.0);
        }
        let k =
            REFERENCE_DENSITY.value() * self.conductance * libm::sqrt(REFERENCE_TEMPERATURE.value() / self.temperature);
        let r = (p2 / p1).max(0.0);
        let (phi, slope) = self.share(r);
        (k * p1 * phi, k * (phi - r * slope), k * slope)
    }

    /// The flow from gauge pressure `a` to gauge pressure `b`, either way, and its slopes in each.
    pub(crate) fn law(&self, a: f64, b: f64) -> (f64, f64, f64) {
        let (pa, pb) = (a + ATMOSPHERE.value(), b + ATMOSPHERE.value());
        if pa >= pb {
            self.forward(pa, pb)
        } else {
            let (q, d2, d1) = self.forward(pb, pa);
            (-q, -d1, -d2)
        }
    }

    /// The same, one way only: nothing flows from `b` to `a`, as through a check valve.
    pub(crate) fn one_way(&self, a: f64, b: f64) -> (f64, f64, f64) {
        if a > b { self.law(a, b) } else { (0.0, 0.0, 0.0) }
    }
}
