//! Nadal's limit and the climb past it.
//!
//! A flange pressed against its rail at contact angle `δ` with friction `μ` holds while the lateral force `Y` over
//! the wheel's vertical load `Q` is at most `(tan δ − μ)/(1 + μ tan δ)` (Nadal 1908): above it the friction on the
//! flange face can no longer stop the wheel sliding up the face. The climb is the geometry of that slide. A wheelset
//! running at angle of attack `ψ` approaches its rail by `ψ` for every metre it rolls; held, the flange stops it; past
//! the limit the approach slides up the face, rising `tan δ` for each unit across, so the flange is over the rail's
//! crown once the wheelset has moved `h / tan δ` across, after `h / (ψ tan δ)` of travel. The distance therefore falls
//! with the angle of attack, as the flange-climb distance criteria found in tests and simulation do (Wu and Elkins,
//! *Vehicle System Dynamics* 33, 1999; AAR Chapter XI). Back below the limit, the wheelset slides back down the same way.

use kn_units::{Meters, Radians};
use libm::tan;

/// A flange face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flange {
    /// The contact angle `δ` on the face.
    pub angle: Radians,
    /// The friction `μ` between flange and rail.
    pub friction: f64,
    /// The flange's height over the tread's contact.
    pub height: Meters,
}

/// Nadal's limit `(tan δ − μ)/(1 + μ tan δ)` on `Y/Q`.
#[must_use]
pub fn nadal(angle: Radians, friction: f64) -> f64 {
    let t = tan(angle.value());
    (t - friction) / (1.0 + friction * t)
}

impl Flange {
    /// How far the wheelset moves across, sliding up, before the flange tops the rail: `h / tan δ`.
    #[must_use]
    pub fn reach(&self) -> Meters {
        let t = tan(self.angle.value());
        if t.is_nan() || t <= 0.0 { Meters::new(0.0) } else { self.height / t }
    }
}

/// A wheelset's state on its rails.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Climb {
    /// On its rails, slid this far up its flange, measured across.
    RailBound(Meters),
    /// Off: its rail contact ends, and its body meets the sleepers and the ground.
    Derailed,
}

impl Default for Climb {
    fn default() -> Self {
        Climb::RailBound(Meters::new(0.0))
    }
}

impl Climb {
    /// Whether the wheelset is off.
    #[must_use]
    pub fn derailed(self) -> bool {
        self == Climb::Derailed
    }

    /// One stretch of `travel` at angle of attack `attack`, the flanging wheel carrying `ratio` = `Y/Q`.
    #[must_use]
    pub fn step(self, flange: &Flange, ratio: f64, attack: Radians, travel: Meters) -> Self {
        let Climb::RailBound(up) = self else { return Climb::Derailed };
        let across = attack.value().abs() * travel.value().abs();
        let next = if ratio > nadal(flange.angle, flange.friction) {
            up.value() + across
        } else {
            (up.value() - across).max(0.0)
        };
        if next >= flange.reach().value() { Climb::Derailed } else { Climb::RailBound(Meters::new(next)) }
    }
}
