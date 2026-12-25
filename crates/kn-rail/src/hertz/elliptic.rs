//! The complete elliptic integrals by the arithmetic–geometric mean (Abramowitz & Stegun §17.6.1–17.6.4).

use core::f64::consts::PI;

use libm::sqrt;

/// Steps of the mean; it doubles its digits each step, so this is well past round-off for any modulus below one.
const STEPS: u32 = 12;

/// `K(e)` and `E(e)` for modulus `e` (`0 ≤ e < 1`): `K = π / (2 M(1, √(1 − e²)))` and
/// `E = K (1 − Σ 2ⁿ⁻¹ cₙ²)` with `c₀ = e`.
#[must_use]
pub fn complete(e: f64) -> (f64, f64) {
    let k2 = (e * e).clamp(0.0, 1.0 - 1e-16);
    let (mut a, mut b) = (1.0, sqrt(1.0 - k2));
    let mut sum = k2 / 2.0;
    let mut power = 0.5;
    for _ in 0..STEPS {
        // Met, they stay so, and nothing more comes to the sum.
        if a == b {
            break;
        }
        let c = (a - b) / 2.0;
        let mean = (a + b) / 2.0;
        b = sqrt(a * b);
        a = mean;
        power *= 2.0;
        sum += power * c * c;
    }
    let k = PI / (2.0 * a);
    (k, k * (1.0 - sum))
}

/// `(K(e) − E(e)) / e²`, by its series where the difference would lose digits: `(π/4)(1 + 3e²/8 + 45e⁴/256)`
/// (Abramowitz & Stegun 17.3.11–17.3.12).
#[must_use]
pub fn difference(e: f64) -> f64 {
    let e2 = e * e;
    if e2 < 1e-4 {
        return PI / 4.0 * (1.0 + 3.0 * e2 / 8.0 + 15.0 * e2 * e2 / 64.0);
    }
    difference_of(e, complete(e))
}

/// The same difference where `K` and `E` are already in hand, so that the means are not run twice: pass
/// `complete(e)` as `whole`. The answer is `difference(e)` to the last bit.
///
/// Below `e² = 1e-4` the difference of two numbers that have met in their first digits is taken from the integrals'
/// own series instead: `(K − E)/e² = (π/4)(1 + 3e²/8 + 15e⁴/64 + …)`, whose terms are
/// `(π/2)(k²/2 + 12k⁴/64 + 30k⁶/256)/k²` from Abramowitz & Stegun §17.3.11 and §17.3.12.
#[must_use]
pub fn difference_of(e: f64, whole: (f64, f64)) -> f64 {
    let e2 = e * e;
    if e2 < 1e-4 {
        return PI / 4.0 * (1.0 + 3.0 * e2 / 8.0 + 15.0 * e2 * e2 / 64.0);
    }
    let (k, ee) = whole;
    (k - ee) / e2
}
