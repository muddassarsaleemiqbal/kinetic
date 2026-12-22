//! The inverse-time thermal law and the trip curves' magnetic releases.

use kn_units::Seconds;

/// An inverse-time thermal law (see the module's notes).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct InverseTime {
    /// The exponent `a`: 2 for a resistively heated bimetal.
    pub exponent: f64,
    /// The operating multiple `k`, of In.
    pub k: f64,
    /// The time constant.
    pub tau: Seconds,
}

/// An automotive blade fuse (ISO 8820-3), see the module's notes.
pub const BLADE_FUSE: InverseTime = InverseTime { exponent: 2.5, k: 1.2, tau: Seconds::new(3.0) };
/// An industrial gG cartridge fuse, 16 to 100 A (IEC 60269-1, Tables 2 and 3), see the module's notes.
pub const GG_FUSE: InverseTime = InverseTime { exponent: 4.5, k: 1.45, tau: Seconds::new(330.0) };
/// A miniature breaker's thermal release (IEC 60898-1).
pub const MCB_THERMAL: InverseTime = InverseTime { exponent: 2.0, k: 1.35, tau: Seconds::new(60.0) };
/// A moulded-case breaker's thermal release (IEC 60947-2).
pub const MCCB_THERMAL: InverseTime = InverseTime { exponent: 2.0, k: 1.17, tau: Seconds::new(200.0) };

impl InverseTime {
    /// Advances the state `theta` over `dt` with `multiple` (I/In) flowing, exactly for a constant current.
    /// Returns whether the element operates.
    pub fn step(&self, theta: &mut f64, multiple: f64, dt: Seconds) -> bool {
        self.advance(theta, multiple, self.decay(dt))
    }

    /// What is left of the state after `dt` with no current, `e^(−dt/τ)`: fixed for a fixed step, so an element
    /// stepped at one rate may keep it for [`InverseTime::advance`].
    #[must_use]
    pub fn decay(&self, dt: Seconds) -> f64 {
        libm::exp(-kn_math::det::max(dt.value(), 0.0) / kn_math::det::max(self.tau.value(), 1e-9))
    }

    /// [`InverseTime::step`] over a step whose [`InverseTime::decay`] is `decay`.
    pub fn advance(&self, theta: &mut f64, multiple: f64, decay: f64) -> bool {
        let m = if multiple.is_finite() { kn_math::det::min(multiple.abs(), 1e3) } else { 1e3 };
        let drive = self.power(m);
        *theta = (*theta - drive).mul_add(decay, drive);
        *theta >= self.limit()
    }

    /// `x^a`: by products and a square root for the laws' exponents 2 and 2.5, which a fuse's commit takes every step
    /// (a `pow` was a fifth of a large harness's network time).
    fn power(&self, x: f64) -> f64 {
        if self.exponent == 2.0 {
            x * x
        } else if self.exponent == 2.5 {
            x * x * libm::sqrt(x)
        } else {
            libm::pow(x, self.exponent)
        }
    }

    /// The state at which it operates, `k^a`.
    #[must_use]
    pub fn limit(&self) -> f64 {
        self.power(self.k)
    }

    /// The time to operate from cold at `multiple` times In; `None` at or below `k`.
    #[must_use]
    pub fn time(&self, multiple: f64) -> Option<Seconds> {
        let drive = self.power(multiple.abs());
        let limit = self.limit();
        (drive > limit).then(|| Seconds::new(self.tau.value() * libm::log(drive / (drive - limit))))
    }
}

/// A breaker's instantaneous (magnetic) characteristic (IEC 60898-1, Table 7).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Curve {
    /// Type B: 3 to 5 In.
    B,
    /// Type C: 5 to 10 In.
    C,
    /// Type D: 10 to 20 In.
    D,
}

impl Curve {
    /// Where this model's magnetic release trips: the middle of the band, as a multiple of In.
    #[must_use]
    pub const fn magnetic(self) -> f64 {
        match self {
            Self::B => 4.0,
            Self::C => 7.5,
            Self::D => 15.0,
        }
    }
}
