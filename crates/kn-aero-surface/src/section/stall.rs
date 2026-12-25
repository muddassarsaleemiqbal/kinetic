//! The Viterna–Corrigan post-stall model (Viterna & Corrigan, *Fixed pitch rotor performance of large horizontal
//! axis wind turbines*, NASA CP-2230, 1982), matched at the stall:
//!
//! ```text
//! C_D,max = 1.11 + 0.018 AR   (at most 2.0)
//! c_l = A₁ sin 2α + A₂ cos²α / sin α,   A₁ = C_D,max / 2,   A₂ = (c_ls − C_D,max sin α_s cos α_s) sin α_s / cos² α_s
//! c_d = B₁ sin²α + B₂ cos α,           B₁ = C_D,max,       B₂ = (c_ds − C_D,max sin² α_s) / cos α_s
//! ```

use kn_math::det;

use super::Coefficients;

/// The model's highest drag coefficient, at 90°, is held at this (§2.2).
const DRAG_CAP: f64 = 2.0;

/// The model matched at one stall.
#[derive(Clone, Copy, Debug)]
pub(super) struct Viterna {
    a1: f64,
    a2: f64,
    b1: f64,
    b2: f64,
}

/// `C_D,max` for aspect ratio `aspect`.
pub(super) fn most(aspect: f64) -> f64 {
    det::min(1.11 + 0.018 * aspect, DRAG_CAP)
}

impl Viterna {
    /// Matched to lift `lift` and drag `drag` at stall angle `stall` (rad, from zero lift), for aspect ratio
    /// `aspect`.
    pub(super) fn new(stall: f64, lift: f64, drag: f64, aspect: f64) -> Self {
        let most = most(aspect);
        let (sin, cos) = det::sin_cos(stall);
        let cos = det::max(cos, 1e-6);
        Self {
            a1: most / 2.0,
            a2: (lift - most * sin * cos) * sin / (cos * cos),
            b1: most,
            b2: (drag - most * sin * sin) / cos,
        }
    }

    /// Its lift and drag at `x` (rad from zero lift, above about a degree).
    pub(super) fn at(&self, x: f64) -> Coefficients {
        let (sin, cos) = det::sin_cos(x);
        let sin_floor = det::max(sin, 1e-3);
        Coefficients {
            lift: self.a1 * 2.0 * sin * cos + self.a2 * cos * cos / sin_floor,
            drag: self.b1 * sin * sin + self.b2 * cos,
            moment: 0.0,
        }
    }
}

/// `3t² − 2t³`, clamped to 0 below and 1 above: a blend whose slope is zero at both ends.
pub(super) fn smoothstep(t: f64) -> f64 {
    let t = det::clamp(t, 0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}
