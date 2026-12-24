//! The ellipse under a load.

use core::f64::consts::PI;

use kn_units::{Meters, Newtons, Pascals};
use libm::{cbrt, log, pow, sqrt};

use super::elliptic::{complete, difference_of};

/// Bisection steps on the axis ratio: 2⁻⁶⁰ of the range.
const STEPS: u32 = 60;
/// The flattest ellipse solved for, `b/a`.
const FLATTEST: f64 = 1e-4;
/// The most tries for a place near it first.
const TRIES: u32 = 8;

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
    let whole = complete(e);
    let d = difference_of(e, whole);
    (whole.0 - d) / (g * g * d)
}

/// The axis ratio at which `B/A` is `want`, by halving [`FLATTEST`]..1, which comes to the same bits on every machine. Where the answer is known to
/// lie `near` a place, a half far from it needs no look; none where the ends of the first one near it say that it does not.
fn halved(want: f64, near: Option<f64>) -> Option<f64> {
    // A rounder ellipse (larger b/a) has a smaller B/A.
    let flatter = |g: f64| ratio(g) > want;
    // What `B/A` is rounded by moves the answer most by a circle, whose `K − E` is a small difference.
    let far = near.map(|g| 1e-13 + 1e-14 / (1.0 - g * g).max(1e-4));
    let known = |g: f64| near.zip(far).filter(|(near, far)| (g - near).abs() > *far).map(|(near, _)| g < near);
    let (mut lo, mut hi) = (FLATTEST, 1.0);
    let mut held = near.is_none();
    for _ in 0..STEPS {
        let mid = (lo + hi) / 2.0;
        let above = match known(mid) {
            Some(above) => above,
            None => {
                if !held && ((lo > FLATTEST && !flatter(lo)) || (hi < 1.0 && flatter(hi))) {
                    return None;
                }
                held = true;
                flatter(mid)
            }
        };
        if above { lo = mid } else { hi = mid }
    }
    // A circle's series meets the integrals at `e² = 1e-4` with a step, across which more than one place may answer.
    let steps = near.is_some_and(|g| (1.0 - g * g - 1e-4).abs() < 1e-6);
    (!steps).then_some((lo + hi) / 2.0)
}

/// About the axis ratio at which `B/A` is `want`: `(B/A)^−p`, `p` near 2/3 everywhere (Johnson, §4.2), taken from the last two tries.
fn near(want: f64) -> f64 {
    let mut power = 0.65;
    let mut g = pow(want, -power).clamp(FLATTEST, 1.0);
    let mut over = ratio(g) / want;
    for _ in 0..TRIES {
        let next = (g * pow(over, power)).clamp(FLATTEST, 1.0);
        if (next - g).abs() < 1e-14 {
            return next;
        }
        let now = ratio(next) / want;
        let found = -log(next / g) / log(now / over);
        if found > 0.4 && found < 1.0 {
            power = found;
        }
        (g, over) = (next, now);
        if (over - 1.0).abs() < 2e-15 {
            break;
        }
    }
    g
}

/// The shape a Hertz contact takes, which the curvatures alone decide: under any load the ellipse keeps these
/// proportions and only its size changes. Working it out takes some twenty pairs of elliptic integrals, so a caller that asks for more than one load on the same curvatures works it out once.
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
    let g = halved(want, Some(near(want))).or_else(|| halved(want, None))?;
    let e = sqrt((1.0 - g * g).max(0.0));
    let whole = complete(e);
    Some(Shape { ratio: g, small, first: kx <= ky, k: whole.0, d: difference_of(e, whole) })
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
    use super::{halved, near};

    /// The halvings that a place near the answer spares give the bits that all sixty do, from a circle to a sliver, and past the step of the circle's series.
    #[test]
    fn the_halvings_spared_change_no_bit() {
        let mut spared = 0;
        for n in 0..4_000 {
            let x = f64::from(n) / 4_000.0;
            for want in [1.0 + x, libm::exp(16.0 * x), 1.0 + 2e-4 * x] {
                if let Some(g) = halved(want, Some(near(want))) {
                    assert_eq!(g.to_bits(), halved(want, None).unwrap().to_bits(), "{want}");
                    spared += 1;
                }
            }
        }
        assert!(spared > 11_800, "{spared} of 12,000");
    }
}
