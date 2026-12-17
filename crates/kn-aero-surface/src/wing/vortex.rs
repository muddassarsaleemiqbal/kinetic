//! The velocity a straight vortex line induces, by the law of Biot and Savart (Katz & Plotkin, *Low-Speed
//! Aerodynamics*, 2nd ed., 2001, §2.11 and eq. 10.115), per unit circulation.

use core::f64::consts::PI;

use kn_math::DVec3;

/// Below this squared distance from a line (relative to the line's own scale) a point is on it and feels nothing
/// from it (the line's own self-induction, which lifting-line theory leaves to the section's own lift).
const ON_LINE: f64 = 1e-20;

/// The velocity at `p` of a segment from `a` to `b` carrying unit circulation along `b − a`.
pub(super) fn segment(p: DVec3, a: DVec3, b: DVec3) -> DVec3 {
    let (r1, r2) = (p - a, p - b);
    let cross = r1.cross(r2);
    let n = cross.length_squared();
    let (l1, l2) = (r1.length(), r2.length());
    let scale = (b - a).length_squared().max(l1 * l1);
    if n <= ON_LINE * scale || l1 == 0.0 || l2 == 0.0 {
        return DVec3::ZERO;
    }
    cross * ((b - a).dot(r1 / l1 - r2 / l2) / (4.0 * PI * n))
}

/// The velocity at `p` of a line starting at `a` and running to infinity along the unit vector `d`, carrying unit
/// circulation along `d`: `(d × r)/|d × r|² (1 + d·r̂) / 4π`.
pub(super) fn semi_infinite(p: DVec3, a: DVec3, d: DVec3) -> DVec3 {
    let r = p - a;
    let l = r.length();
    let cross = d.cross(r);
    let n = cross.length_squared();
    if l == 0.0 || n <= ON_LINE * l * l {
        return DVec3::ZERO;
    }
    cross * ((1.0 + d.dot(r) / l) / (4.0 * PI * n))
}

/// The velocity at `p` of a horseshoe vortex of unit circulation: in from infinity along `−d` to `a`, bound from `a`
/// to `b`, and out from `b` to infinity along `d` (the trailing legs follow the wing's downstream direction `d`).
pub(super) fn horseshoe(p: DVec3, a: DVec3, b: DVec3, d: DVec3) -> DVec3 {
    segment(p, a, b) + semi_infinite(p, b, d) - semi_infinite(p, a, d)
}
