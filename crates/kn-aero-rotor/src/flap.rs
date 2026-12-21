//! The blade's flap, stepped exactly as a damped oscillator (§4.4).
//!
//! Over each sub-interval the flap angle obeys `β̈ + c β̇ + ω² β = g`, with the aerodynamic damping
//! `c = γ Ω / 8` (`γ` the Lock number), the stiffness `ω²` (centrifugal, the hinge spring and the pitch-flap coupling)
//! and everything else held in `g` at the sub-interval's midpoint. The homogeneous part has a closed form
//! (Meirovitch, *Fundamentals of Vibrations*, 2001, §2.5), so a stiff, lightly damped flap is stepped without the
//! explicit integrator's limit on `Ω h`. With `a = −c/2`, `d² = ω² − c²/4`, `E = eᵃᵗ` and `S`, `C` the sine and
//! cosine of `d t` (hyperbolic when `d²` is negative, `S = sin(d t)/d`):
//!
//! ```text
//! β(t) = E [(C − a S) β₀ + S β̇₀] + Γ_β g,      β̇(t) = E [−ω² S β₀ + (C + a S) β̇₀] + Γ_β̇ g
//! Γ_β̇ = E S,                                    Γ_β = (1 − E (C − a S)) / ω²
//! ```
//!
//! When `ω² t²` is below 1e-4, `Γ_β` would lose digits to cancellation, so the step is a Taylor series in `t` from the
//! equation's own derivatives instead, over pieces short enough that `|c| t ≤ 0.5` in each.

#[cfg(test)]
mod tests;

use kn_math::det;

/// Below this `ω² t²` the step is a Taylor series.
const SOFT: f64 = 1.0e-4;
/// Below this `|d²| t²` the sine and cosine are their series.
const SERIES: f64 = 1.0e-6;
/// The Taylor series' order, and the `|c| t` that each of its pieces keeps under.
const ORDER: u32 = 24;
const PIECE: f64 = 0.5;

/// The exact step of `ẍ + c ẋ + ω² x = g` over a fixed time, as an affine map of `(x, ẋ, g)`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Propagator {
    xx: f64,
    xv: f64,
    vx: f64,
    vv: f64,
    gx: f64,
    gv: f64,
}

impl Propagator {
    /// The step over time `t` with damping `c` and stiffness `ω²`.
    #[must_use]
    pub fn new(damping: f64, stiffness: f64, t: f64) -> Self {
        if (stiffness * t * t).abs() < SOFT {
            return Self::taylor(damping, stiffness, t);
        }
        let a = -0.5 * damping;
        let d2 = stiffness - a * a;
        let (s, c) = if (d2 * t * t).abs() < SERIES {
            (t * (1.0 - d2 * t * t / 6.0), 1.0 - 0.5 * d2 * t * t)
        } else if d2 > 0.0 {
            let d = det::sqrt(d2);
            let (sin, cos) = det::sin_cos(d * t);
            (sin / d, cos)
        } else {
            let d = det::sqrt(-d2);
            let (up, down) = (det::exp(d * t), det::exp(-d * t));
            (0.5 * (up - down) / d, 0.5 * (up + down))
        };
        let e = det::exp(a * t);
        let xx = e * (c - a * s);
        Self { xx, xv: e * s, vx: -e * stiffness * s, vv: e * (c + a * s), gx: (1.0 - xx) / stiffness, gv: e * s }
    }

    /// The state after the step from `(x, ẋ)` under the constant forcing `g`.
    #[must_use]
    pub fn apply(&self, x: f64, v: f64, g: f64) -> (f64, f64) {
        (self.xx * x + self.xv * v + self.gx * g, self.vx * x + self.vv * v + self.gv * g)
    }

    /// The step as a Taylor series, built from the responses to a unit `x`, `ẋ` and `g`.
    fn taylor(damping: f64, stiffness: f64, t: f64) -> Self {
        let pieces = det::max(1.0, (damping.abs() * t / PIECE).ceil());
        let h = t / pieces;
        let run = |x0: f64, v0: f64, g: f64| {
            let (mut x, mut v) = (x0, v0);
            let mut done = 0.0;
            while done < pieces - 0.5 {
                (x, v) = series(damping, stiffness, h, x, v, g);
                done += 1.0;
            }
            (x, v)
        };
        let (xx, vx) = run(1.0, 0.0, 0.0);
        let (xv, vv) = run(0.0, 1.0, 0.0);
        let (gx, gv) = run(0.0, 0.0, 1.0);
        Self { xx, xv, vx, vv, gx, gv }
    }
}

/// `x(h)` and `ẋ(h)` by Taylor's series to [`ORDER`], each derivative from the equation:
/// `x⁽ᵏ⁺²⁾ = −c x⁽ᵏ⁺¹⁾ − ω² x⁽ᵏ⁾`, plus `g` for `k = 0`.
fn series(damping: f64, stiffness: f64, h: f64, x0: f64, v0: f64, g: f64) -> (f64, f64) {
    let (mut previous, mut current) = (x0, v0);
    // `term` is `h^k / k!` for the derivative `x⁽ᵏ⁾` that `previous` holds.
    let (mut x, mut v, mut term) = (x0, 0.0, 1.0);
    let mut forcing = g;
    for k in 1..=ORDER {
        // `current` is `x⁽ᵏ⁾`; `term` moves to `h^k / k!`.
        v += term * current;
        term *= h / f64::from(k);
        x += term * current;
        let next = forcing - damping * current - stiffness * previous;
        forcing = 0.0;
        (previous, current) = (current, next);
    }
    (x, v)
}
