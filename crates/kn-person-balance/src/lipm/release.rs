//! Lean-and-release (PER-02 (e)): the largest forward lean a person recovers from with one step, the test of
//! Thelen et al., "Effects of age on rapid ankle torque development", *J. Gerontology* 1997 (young men 32.5°) and
//! Wojcik et al., *J. Gerontology* 1999 (young women 30.7°), SD about 3°.
//!
//! Released from rest at a lean `θ₀`, the body falls as a rigid pendulum about the ankles, `θ̈ = (g / L) sin θ`, `L`
//! the centre of mass's height standing. After the reaction and the swing the step lands; it recovers when the
//! capture point then, `ξ = x + ẋ / ω` at the height reached, lies within the longest step plus the toe's reach.

use kn_math::det;
use kn_units::Radians;

use super::{G, Stance, omega};

/// The integration step, s.
const DT: f64 = 1.0 / 4800.0;

/// Whether `stance` recovers with one step from a lean of `lean`.
#[must_use]
pub fn recovers_lean(stance: &Stance, lean: Radians) -> bool {
    let l = stance.height.value();
    if l <= 0.0 {
        return false;
    }
    let (mut th, mut w, mut t) = (lean.value(), 0.0, 0.0);
    let land = stance.reaction.value() + stance.swing.value();
    while t < land {
        // Semi-implicit Euler at 4.8 kHz.
        w += G / l * det::sin(th) * DT;
        th += w * DT;
        t += DT;
        if th >= core::f64::consts::FRAC_PI_2 {
            return false;
        }
    }
    let (s, c) = det::sin_cos(th);
    let (x, v, z) = (l * s, l * w * c, l * c);
    let xi = x + v / omega(G, z);
    xi - stance.foot.ahead.value() <= stance.longest_step.value()
}

/// The largest lean `stance` recovers from with one step, to a hundredth of a degree.
#[must_use]
pub fn lean_release_limit(stance: &Stance) -> Radians {
    let (mut lo, mut hi) = (0.0, 60.0 * (core::f64::consts::PI / 180.0));
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if recovers_lean(stance, Radians::new(mid)) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Radians::new(lo)
}
