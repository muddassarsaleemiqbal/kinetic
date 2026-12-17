//! The ellipse under a load.

use core::f64::consts::PI;

use kn_units::{Meters, Newtons, Pascals};
use libm::{cbrt, sqrt};

use super::elliptic::{complete, difference};

/// Bisection steps on the axis ratio: 2⁻⁶⁰ of the range.
const STEPS: u32 = 60;
/// The flattest ellipse solved for, `b/a`.
const FLATTEST: f64 = 1e-4;

/// A Hertz contact.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Patch {
    /// The semi-axis along the first direction given.
    pub along: Meters,
    /// The semi-axis along the second.
    pub across: Meters,
    /// The bodies' approach.
    pub approach: Meters,
    /// The peak pressure `3 N / (2π a b)`.
    pub peak: Pascals,
}

/// The contact modulus `E*` of two bodies of moduli `E₁`, `E₂` and Poisson's ratios `ν₁`, `ν₂`.
#[must_use]
pub fn contact_modulus(first: (Pascals, f64), second: (Pascals, f64)) -> Pascals {
    let c = |(e, nu): (Pascals, f64)| (1.0 - nu * nu) / e.value();
    Pascals::new(1.0 / (c(first) + c(second)))
}

/// `B/A` as a function of the axis ratio `g = b/a`, rising from one as the ellipse flattens. Johnson's
/// `(E/g² − K) / (K − E)` is rewritten with `D = (K − E)/e²` as `(K − D) / (g² D)`, which loses no digits as `e → 0`.
fn ratio(g: f64) -> f64 {
    let e = sqrt((1.0 - g * g).max(0.0));
    let (k, _) = complete(e);
    let d = difference(e);
    (k - d) / (g * g * d)
}

/// The Hertz patch under normal load `load` between bodies whose relative curvatures (the sums of both bodies'
/// curvatures, `1/R' + 1/R''`) are `curvature` along the first direction and across it, with contact modulus
/// `modulus`; `None` for no load, or a curvature that is not positive.
#[must_use]
pub fn patch(load: Newtons, curvature: (f64, f64), modulus: Pascals) -> Option<Patch> {
    let (kx, ky) = curvature;
    let (n, es) = (load.value(), modulus.value());
    if n.is_nan() || n <= 0.0 || kx.is_nan() || kx <= 0.0 || ky.is_nan() || ky <= 0.0 || es.is_nan() || es <= 0.0 {
        return None;
    }
    // Johnson's A and B are half the relative curvatures; A the smaller.
    let (small, large) = if kx <= ky { (kx / 2.0, ky / 2.0) } else { (ky / 2.0, kx / 2.0) };
    let want = large / small;
    let (mut lo, mut hi) = (FLATTEST, 1.0);
    for _ in 0..STEPS {
        let mid = (lo + hi) / 2.0;
        // A rounder ellipse (larger b/a) has a smaller B/A.
        if ratio(mid) > want { lo = mid } else { hi = mid }
    }
    let g = (lo + hi) / 2.0;
    let e = sqrt((1.0 - g * g).max(0.0));
    let a = cbrt(3.0 * n * difference(e) / (2.0 * PI * es * small));
    let b = g * a;
    let (k, _) = complete(e);
    let approach = 3.0 * n * k / (2.0 * PI * a * es);
    // The long axis lies across the direction of the smaller curvature.
    let (along, across) = if kx <= ky { (a, b) } else { (b, a) };
    Some(Patch {
        along: Meters::new(along),
        across: Meters::new(across),
        approach: Meters::new(approach),
        peak: Pascals::new(3.0 * n / (2.0 * PI * a * b)),
    })
}
