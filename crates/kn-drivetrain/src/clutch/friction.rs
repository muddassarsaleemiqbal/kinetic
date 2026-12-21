//! One friction curve for a clutch's sticking and slipping (`machines-drivetrain.md` §2.1, pre-validation
//! 2026-12-12): the Stribeck law `μ(ω) = μ_k + (μ_s − μ_k) exp(−|ω| / ω_s)` (Armstrong-Hélouvry, Dupont and Canudas de
//! Wit, "A survey of models, analysis tools and compensation methods for the control of machines with friction",
//! Automatica 30 (7), 1994), a stuck clutch holding `μ(0)` of the same curve.

use kn_units::RadiansPerSecond;

/// A Stribeck friction curve.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Stribeck {
    /// The coefficient at no slip.
    pub stuck: f64,
    /// The coefficient at high slip.
    pub sliding: f64,
    /// The slip over which it falls from the first to the second, `ω_s`.
    pub width: RadiansPerSecond,
}

impl Stribeck {
    /// A curve with no fall: `μ` at every slip (wet plates in oil, a bolted coupling's faces).
    #[must_use]
    pub const fn flat(mu: f64) -> Self {
        Self { stuck: mu, sliding: mu, width: RadiansPerSecond::new(1.0) }
    }

    /// An organic dry facing: the design's `ω_s` ≈ 2 rad/s (`machines-drivetrain.md` §2.1) between a sticking `μ_s`
    /// and a sliding `μ_k`.
    #[must_use]
    pub const fn organic(stuck: f64, sliding: f64) -> Self {
        Self { stuck, sliding, width: RadiansPerSecond::new(2.0) }
    }

    /// The coefficient at slip `slip`, rad/s.
    #[must_use]
    pub fn mu(&self, slip: f64) -> f64 {
        self.sliding + (self.stuck - self.sliding) * self.fall(slip)
    }

    /// The coefficient's slope with the slip's size at `slip`, s/rad (never positive while `μ_s ≥ μ_k`).
    #[must_use]
    pub fn slope(&self, slip: f64) -> f64 {
        let w = self.width.value();
        if w > 0.0 { -(self.stuck - self.sliding) * self.fall(slip) / w } else { 0.0 }
    }

    /// `exp(−|ω| / ω_s)`.
    fn fall(&self, slip: f64) -> f64 {
        let w = self.width.value();
        if w > 0.0 { libm::exp(-slip.abs() / w) } else { 0.0 }
    }
}
