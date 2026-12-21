//! The smooth clamp, the high pass, and tilt.

use core::f64::consts::PI;

use kn_math::det;

/// `limit · tanh(x / limit)`: the identity near zero, never past `±limit`, smooth everywhere. Zero for a zero limit.
#[must_use]
pub fn soft_clamp(x: f64, limit: f64) -> f64 {
    if limit > 0.0 { limit * det::tanh(x / limit) } else { 0.0 }
}

/// A roll (about the view's forward axis, right side down positive) and a pitch (nose up positive), radians.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tilt {
    /// Roll, radians.
    pub roll: f64,
    /// Pitch, radians.
    pub pitch: f64,
}

impl Tilt {
    /// `self − other`, each angle wrapped into (−π, π].
    #[must_use]
    pub fn minus(self, other: Self) -> Self {
        Self { roll: wrap(self.roll - other.roll), pitch: wrap(self.pitch - other.pitch) }
    }
}

/// An angle wrapped into (−π, π].
fn wrap(a: f64) -> f64 {
    let w = a - 2.0 * PI * ((a + PI) / (2.0 * PI)).floor();
    if w <= -PI { w + 2.0 * PI } else { w }
}

/// A first-order high pass `y' = −y/τ + x'` on a roll and a pitch, discretised by the bilinear transform, so a tilt
/// held steady fades and a quick one passes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HighPass {
    last_in: Tilt,
    out: Tilt,
    primed: bool,
}

impl HighPass {
    /// The next output for input `x` after `dt`, with corner `corner` Hz.
    pub fn run(&mut self, x: Tilt, corner: f64, dt: f64) -> Tilt {
        if !self.primed {
            self.primed = true;
            self.last_in = x;
            return self.out;
        }
        let k = 2.0 * PI * corner.max(0.0) * dt.max(0.0);
        let a = (2.0 - k) / (2.0 + k);
        let b = 2.0 / (2.0 + k);
        let d = x.minus(self.last_in);
        self.out = Tilt { roll: a * self.out.roll + b * d.roll, pitch: a * self.out.pitch + b * d.pitch };
        self.last_in = x;
        self.out
    }

    /// Cleared, the next input taken as the new rest.
    pub fn reset(&mut self) {
        *self = Self::default();
    }
}
