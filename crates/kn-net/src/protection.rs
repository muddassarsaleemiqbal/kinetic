//! Protective devices' time-current laws, shared by fuses and breakers.
//!
//! Each thermal element is an inverse-time law, `dθ/dt = ((I/In)^a − θ)/τ`, operating when `θ ≥ k^a`: a body heated
//! by `I^a` and cooled in proportion to its rise (Wright & Newbery, *Electric Fuses*, 3rd ed., ch. 3). From cold at
//! a constant multiple `m` it operates after `t = τ ln(m^a / (m^a − k^a))`, and never at or below `m = k`.
//!
//! - [`BLADE_FUSE`]: automotive blade fuses (ISO 8820-3, the type C/F blade bands as manufacturers publish them:
//!   at 110 % no opening in 100 h; 135 % within 0.75 s to 600 s; 200 % within 0.15 s to 5 s; 350 % within 0.06 s
//!   to 0.5 s; 600 % within 0.02 s to 0.1 s). With `a = 2.5`, `k = 1.2` and `τ = 3 s` this law opens at 135 % in
//!   4.1 s, at 200 % in 0.98 s, at 350 % in 0.21 s and at 600 % in 0.054 s, inside every band.
//! - [`MCB_THERMAL`]: a miniature breaker's bimetal (IEC 60898-1, Table 7): `k = 1.35`, `τ = 60 s` holds 1.13 In
//!   indefinitely, trips at 1.45 In in about two minutes (the standard: within an hour) and at 2.55 In in 20 s
//!   (1 to 60 s).
//! - [`MCCB_THERMAL`]: a moulded-case breaker's long-time release (IEC 60947-2, 7.2.1.2.4 and Table 6, over
//!   63 A): `k = 1.17` holds 1.05 In and trips at 1.30 In in about five minutes (within two hours), at 2 In in 84 s
//!   and at 6 In in 8 s, inside a thermal-magnetic frame's published long-time band.
//! - Magnetic releases trip at once above a multiple of In in their curve's band (IEC 60898-1, Table 7: B 3-5,
//!   C 5-10, D 10-20 In), here the band's middle ([`Curve::magnetic`]).
//!
//! These laws and constants are carried over from the first game's validated protection models.

use kn_units::Seconds;

/// An inverse-time thermal law (see the module's notes).
#[derive(Clone, Copy, Debug, PartialEq)]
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
/// A miniature breaker's thermal release (IEC 60898-1).
pub const MCB_THERMAL: InverseTime = InverseTime { exponent: 2.0, k: 1.35, tau: Seconds::new(60.0) };
/// A moulded-case breaker's thermal release (IEC 60947-2).
pub const MCCB_THERMAL: InverseTime = InverseTime { exponent: 2.0, k: 1.17, tau: Seconds::new(200.0) };

impl InverseTime {
    /// Advances the state `theta` over `dt` with `multiple` (I/In) flowing, exactly for a constant current.
    /// Returns whether the element operates.
    pub fn step(&self, theta: &mut f64, multiple: f64, dt: Seconds) -> bool {
        let m = if multiple.is_finite() { kn_math::det::min(multiple.abs(), 1e3) } else { 1e3 };
        let drive = libm::pow(m, self.exponent);
        let decay = libm::exp(-kn_math::det::max(dt.value(), 0.0) / kn_math::det::max(self.tau.value(), 1e-9));
        *theta = (*theta - drive).mul_add(decay, drive);
        *theta >= self.limit()
    }

    /// The state at which it operates, `k^a`.
    #[must_use]
    pub fn limit(&self) -> f64 {
        libm::pow(self.k, self.exponent)
    }

    /// The time to operate from cold at `multiple` times In; `None` at or below `k`.
    #[must_use]
    pub fn time(&self, multiple: f64) -> Option<Seconds> {
        let drive = libm::pow(multiple.abs(), self.exponent);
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
