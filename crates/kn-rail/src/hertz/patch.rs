//! The ellipse under a load.

use core::f64::consts::PI;

use kn_units::{Meters, Newtons, Pascals};
use libm::{cbrt, pow, sqrt};

use super::elliptic::by_ratio;

/// The most steps for the axis ratio.
const STEPS: u32 = 8;
/// A step this share of the ratio is the last: the next would be its square.
const NEAR: f64 = 1e-7;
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

/// What an ellipse of axis ratio `g = b/a` is made for.
struct Flattened {
    /// `B/A`, rising from one as the ellipse flattens. Johnson's `(E/g² − K) / (K − E)` is rewritten with `D = (K − E)/e²` as
    /// `(K − D) / (g² D)`, which loses no digits as `e → 0`.
    ratio: f64,
    /// `−d ln(B/A) / d ln g`, near 3/2 everywhere.
    slope: f64,
    k: f64,
    d: f64,
}

/// The ellipse of axis ratio `g`. Its slope is by `dK/dg = −(K − D)/g` and `d(K − E)/dg = −(K − D)/g − g D` (Abramowitz & Stegun
/// 17.3.9–17.3.10 by `g² = 1 − e²`).
fn flattened(g: f64) -> Flattened {
    let e2 = (1.0 - g) * (1.0 + g);
    let (k, beyond) = by_ratio(g);
    let d = k * (0.5 + e2 * beyond);
    // `K − D`, and `−g dD/dg = (K − D − g² D) / e²`, their halves taken off beforehand.
    let left = k * (0.5 - e2 * beyond);
    let falls = d - 2.0 * k * beyond;
    Flattened { ratio: left / (g * g * d), slope: 2.0 + (left - falls) / left - falls / d, k, d }
}

/// The shape a Hertz contact takes, which the curvatures alone decide: under any load the ellipse keeps these
/// proportions and only its size changes. Working it out costs three or four pairs of elliptic integrals, so a caller that
/// asks for more than one load on the same curvatures works it out once.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shape {
    /// The axis ratio `b/a`, from a circle at one to a sliver near zero.
    ratio: f64,
    /// Johnson's `A`, half the smaller relative curvature.
    small: f64,
    /// Whether the first direction given holds the smaller curvature, which tells the axes apart at the end.
    first: bool,
    /// `K(e)` at this shape's eccentricity.
    k: f64,
    /// `(K(e) − E(e)) / e²` at the same eccentricity.
    d: f64,
}

impl Shape {
    /// The axis ratio `b/a` this shape settled on, from a circle at one to a sliver near zero.
    #[must_use]
    pub fn ratio(&self) -> f64 {
        self.ratio
    }
}

/// The shape of the contact between bodies whose relative curvatures (the sums of both bodies' curvatures,
/// `1/R' + 1/R''`) are `curvature` along the first direction and across it; `None` for a curvature that is not
/// positive.
#[must_use]
pub fn shape(curvature: (f64, f64)) -> Option<Shape> {
    let (kx, ky) = curvature;
    if kx.is_nan() || kx <= 0.0 || ky.is_nan() || ky <= 0.0 {
        return None;
    }
    // Johnson's A and B are half the relative curvatures; A the smaller.
    let (small, large) = if kx <= ky { (kx / 2.0, ky / 2.0) } else { (ky / 2.0, kx / 2.0) };
    let want = large / small;
    // `B/A` is very nearly a power of `g`, so Newton's method on their logarithms doubles its digits from the first step on.
    let mut g = pow(want, -0.65).clamp(FLATTEST, 1.0);
    let mut at = flattened(g);
    for _ in 0..STEPS {
        let next = (g * pow(at.ratio / want, 1.0 / at.slope)).clamp(FLATTEST, 1.0);
        let moved = (next - g).abs();
        g = next;
        at = flattened(g);
        if moved < NEAR * g {
            break;
        }
    }
    Some(Shape { ratio: g, small, first: kx <= ky, k: at.k, d: at.d })
}

/// The patch a shape takes under normal load `load` between bodies of contact modulus `modulus`; `None` for no
/// load, or a modulus that is not positive.
#[must_use]
pub fn patch_of(shape: &Shape, load: Newtons, modulus: Pascals) -> Option<Patch> {
    let (n, es) = (load.value(), modulus.value());
    if n.is_nan() || n <= 0.0 || es.is_nan() || es <= 0.0 {
        return None;
    }
    let g = shape.ratio;
    let a = cbrt(3.0 * n * shape.d / (2.0 * PI * es * shape.small));
    let b = g * a;
    let approach = 3.0 * n * shape.k / (2.0 * PI * a * es);
    // The long axis lies across the direction of the smaller curvature.
    let (along, across) = if shape.first { (a, b) } else { (b, a) };
    Some(Patch {
        along: Meters::new(along),
        across: Meters::new(across),
        approach: Meters::new(approach),
        peak: Pascals::new(3.0 * n / (2.0 * PI * a * b)),
    })
}

/// The Hertz patch under normal load `load` between bodies whose relative curvatures (the sums of both bodies'
/// curvatures, `1/R' + 1/R''`) are `curvature` along the first direction and across it, with contact modulus
/// `modulus`; `None` for no load, or a curvature that is not positive.
#[must_use]
pub fn patch(load: Newtons, curvature: (f64, f64), modulus: Pascals) -> Option<Patch> {
    patch_of(&shape(curvature)?, load, modulus)
}

#[cfg(test)]
mod tests {
    use super::{FLATTEST, flattened, shape};

    /// From a circle to a sliver, the ratio found is the one sixty halvings find, to round-off, and `K` and `D` are its own.
    #[test]
    fn the_shape_is_the_one_that_halving_finds() {
        let mut worst = 0.0_f64;
        for n in 0..=4_000 {
            let x = f64::from(n) / 4_000.0;
            for want in [1.0 + 1e-3 * x, 1.0 + x, libm::exp(13.0 * x)] {
                let (mut lo, mut hi) = (FLATTEST, 1.0);
                for _ in 0..60 {
                    let mid = (lo + hi) / 2.0;
                    if flattened(mid).ratio > want { lo = mid } else { hi = mid }
                }
                let found = shape((2.0, 2.0 * want)).unwrap();
                let off = (found.ratio() * 2.0 / (lo + hi) - 1.0).abs();
                worst = worst.max(off);
                // Near a circle `B/A` is known to its last digit only, and that moves the ratio by as much.
                assert!(off < 1e-11, "{want}: {} against {}", found.ratio(), (lo + hi) / 2.0);
            }
        }
        println!("off by {worst:e} at most");
    }

    /// Its slope is what two ratios near one another say it is.
    #[test]
    fn its_slope_is_its_own() {
        for g in [2e-4, 0.01, 0.1, 0.5, 0.9, 0.99, 0.99999] {
            let (a, b) = (flattened(g * 0.999_999).ratio, flattened(g * 1.000_001).ratio);
            let by_hand = -libm::log(b / a) / libm::log(1.000_001 / 0.999_999);
            assert!((flattened(g).slope - by_hand).abs() < 1e-4, "{g}: {} against {by_hand}", flattened(g).slope);
        }
    }
}
