//! Savkoor's velocity-dependent sliding friction (Savkoor, "On the friction of rubber", *Wear* 8(3):222–237, 1965;
//! Svendenius 2007, §3.3):
//!
//! ```text
//! μ_s(v_s) = μ_∞ + (μ_0 − μ_∞) · exp(−(v_s / v_m)^h)
//! ```
//!
//! given here as the ratio `μ_s / μ_0`. `tyres.md` §2.3 asks for `μ_∞ / μ_0` calibrated from published
//! locked-wheel data, expected at 0.65–0.75 on dry asphalt, with `v_m = 3 m/s` and `h = 0.75` from the design. The
//! data: a passenger car's tyre on dry asphalt at 40 km/h under 1035 lb, locked, gave "about 680 lbs." against a
//! peak of 910, "nearly 75 percent" (Snyder, Jones, Grygier and Garrott, *NHTSA Light Vehicle ABS Performance Test
//! Development*, DOT HS 809 747, NHTSA, 2005, Fig. 4.2 and 4.7). Locked
//! at 40 km/h the slip speed is 11.1 m/s, where the law above gives `r + (1 − r) e^(−(11.1/3)^0.75)`, so the 0.747
//! measured sets `r = (0.747 − 0.069) / (1 − 0.069) = 0.73` (`docs/decisions.md` §284). It was 0.70, the range's middle,
//! until that data was in hand (§166).

use kn_units::MetersPerSecond;

/// The sliding friction's fall with slip speed.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Savkoor {
    /// `μ_∞ / μ_0`: what is left at high sliding speed.
    pub residual: f64,
    /// The speed `v_m` of the fall.
    pub speed: MetersPerSecond,
    /// The exponent `h_v`.
    pub exponent: f64,
}

impl Savkoor {
    /// Dry asphalt: `μ_∞ / μ_0 = 0.73` (NHTSA's locked-to-peak ratio, module documentation), `v_m = 3 m/s`,
    /// `h_v = 0.75`.
    pub const DRY: Self = Self { residual: 0.73, speed: MetersPerSecond::new(3.0), exponent: 0.75 };

    /// No fall: the sliding friction is the static friction at every speed.
    pub const NONE: Self = Self { residual: 1.0, speed: MetersPerSecond::new(1.0), exponent: 1.0 };

    /// `μ_s / μ_0` at slip speed `slip`: 1 at rest, falling to `residual`.
    #[must_use]
    pub fn ratio(&self, slip: MetersPerSecond) -> f64 {
        let vm = self.speed.value();
        if vm.is_nan() || vm <= 0.0 {
            return self.residual;
        }
        let x = libm::pow(slip.value().abs() / vm, self.exponent);
        self.residual + (1.0 - self.residual) * libm::exp(-x)
    }
}
