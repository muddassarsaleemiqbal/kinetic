//! Two surfaces in one plane (CK-5): which of them is seen is the rounding's choice, pixel by pixel, and it chooses
//! again as the camera moves.

use kn_math::DVec3;

#[cfg(test)]
mod tests;

/// The least gap two surfaces over one another may have, m: what single-precision depth can tell apart a kilometre
/// away (MS-6), farther than any lab is looked at from.
pub const GAP: f64 = 5e-4;
/// How far their planes may lean from one another and still be one, the sine of 1°.
const LEAN: f64 = 0.0175;
/// The least of them that must lie over one another, m².
const LEAST: f64 = 1e-4;

/// A triangle where it is drawn, m.
pub type Triangle = [DVec3; 3];

/// The box round some points, lowest and highest.
#[must_use]
pub fn bounds<'a>(points: impl IntoIterator<Item = &'a DVec3>) -> [DVec3; 2] {
    let start = [DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)];
    points.into_iter().fold(start, |[lo, hi], p| [lo.min(*p), hi.max(*p)])
}

/// Whether two boxes come within [`GAP`] of each other.
#[must_use]
pub fn meet([al, ah]: [DVec3; 2], [bl, bh]: [DVec3; 2]) -> bool {
    (al - DVec3::splat(GAP)).cmple(bh).all() && (bl - DVec3::splat(GAP)).cmple(ah).all()
}

/// Twice a triangle's area along its normal.
fn across([a, b, c]: Triangle) -> DVec3 {
    (b - a).cross(c - a)
}

/// The way a triangle faces; nothing for one with no area.
#[must_use]
pub fn faces(t: Triangle) -> DVec3 {
    across(t).normalize_or_zero()
}

/// How much of `t` lies over `u`, m², where both face the same way, in one plane to within [`GAP`]; 0 otherwise. Two
/// that face apart hide one another, unless they are `seen` together, as with a sheet that is drawn from both sides.
#[must_use]
pub fn over(t: Triangle, u: Triangle, seen: bool) -> f64 {
    let (n, m) = (across(t), across(u));
    let (Some(n), Some(m)) = (n.try_normalize(), m.try_normalize()) else { return 0.0 };
    if (n.dot(m) <= 0.0 && !seen) || n.cross(m).length() > LEAN {
        return 0.0;
    }
    // What of `u` is over `t`, by cutting it at each of `t`'s sides.
    let mut left = u.to_vec();
    let [a, b, c] = t;
    for (from, to) in [(a, b), (b, c), (c, a)] {
        let inward = n.cross(to - from);
        let side = |p: DVec3| inward.dot(p - from);
        let mut kept = Vec::with_capacity(left.len() + 1);
        for (p, q) in left.iter().zip(left.iter().cycle().skip(1)) {
            let (sp, sq) = (side(*p), side(*q));
            if sp >= 0.0 {
                kept.push(*p);
            }
            if (sp >= 0.0) != (sq >= 0.0) {
                kept.push(*p + (*q - *p) * (sp / (sp - sq)));
            }
        }
        left = kept;
    }
    let Some(first) = left.first().copied() else { return 0.0 };
    let twice: DVec3 =
        left.windows(2).map(|w| if let [p, q] = w { (*p - first).cross(*q - first) } else { DVec3::ZERO }).sum();
    let area = 0.5 * twice.dot(n).abs();
    // The gap over the part they share.
    let gaps = left.iter().map(|p| (*p - a).dot(n).abs());
    let nearest = gaps.fold(f64::INFINITY, f64::min);
    if area >= LEAST && nearest < GAP { area } else { 0.0 }
}
