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

/// `K(e)` by the axis ratio `g = √(1 − e²)` (`0 < g ≤ 1`), and `S` in `(K − E) / e² = K (1/2 + e² S)`: the means' halved
/// differences are `cₙ = e² qₙ`, `q₁ = 1 / (2 (1 + g))` and `qₙ₊₁ = e² qₙ² / (4 aₙ₊₁)`, so `S = Σ 2ⁿ⁻¹ qₙ²` is a sum of positive
/// terms and no digit is lost, by a circle or a sliver.
#[must_use]
pub fn by_ratio(g: f64) -> (f64, f64) {
    let e2 = (1.0 - g) * (1.0 + g);
    let (mut a, mut b) = ((1.0 + g) / 2.0, sqrt(g));
    let mut q = 1.0 / (2.0 * (1.0 + g));
    let (mut sum, mut power) = (q * q, 1.0);
    for _ in 0..STEPS {
        let mean = (a + b) / 2.0;
        b = sqrt(a * b);
        a = mean;
        q = e2 * q * q / (4.0 * a);
        power *= 2.0;
        let more = power * q * q;
        sum += more;
        // Each is under the square of the last, so nothing more comes to the sum.
        if more <= 1e-17 * sum {
            break;
        }
    }
    (PI / (2.0 * a), sum)
}

/// `(K(e) − E(e)) / e²`, by its series where the difference would lose digits: `(π/4)(1 + 3e²/8 + 15e⁴/64)`
/// (Abramowitz & Stegun 17.3.11–17.3.12).
#[must_use]
pub fn difference(e: f64) -> f64 {
    let e2 = e * e;
    if e2 < 1e-4 {
        return PI / 4.0 * (1.0 + 3.0 * e2 / 8.0 + 15.0 * e2 * e2 / 64.0);
    }
    let (k, ee) = complete(e);
    (k - ee) / e2
}
