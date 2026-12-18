//! Ground effect on a wing (§2.1): Wieselsberger's fit for how much of a wing's induced drag the ground takes away
//! at a height `h` over a span `b` (Wieselsberger, *Wing Resistance Near the Ground*, NACA TM 77, 1922; the fit as
//! McCormick gives it, *Aerodynamics, Aeronautics and Flight Mechanics*, 2nd ed. 1995, §4.4):
//!
//! ```text
//! σ = (1 − 1.32 h/b) / (1.05 + 7.4 h/b),   C_Di,ground = (1 − σ) C_Di,free
//! ```
//!
//! fitted over `0.033 ≤ h/b ≤ 0.25`; past that it is carried on to its zero at `h/b = 1/1.32`, and nothing above.

use kn_math::det;
use kn_units::Meters;

/// The share `σ` of a wing's induced drag that the ground takes away at height `height` under a wing of `span`,
/// between 0 (free air) and 1.
#[must_use]
pub fn wieselsberger(height: Meters, span: Meters) -> f64 {
    let b = span.value();
    if b <= 0.0 {
        return 0.0;
    }
    let ratio = det::max(height.value() / b, 0.0);
    det::clamp((1.0 - 1.32 * ratio) / (1.05 + 7.4 * ratio), 0.0, 1.0)
}
