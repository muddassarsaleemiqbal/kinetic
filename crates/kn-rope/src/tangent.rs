//! Where a straight span of rope meets the rims it runs over: the tangent from a point to a circle, the common
//! tangent of two circles, and the angle a rope wraps a rim.
//!
//! A taut rope between two rims leaves the first along its tangent and meets the second along its tangent (a
//! flexible string under tension takes the shortest path, which is straight where it is free and touches each rim
//! along an arc; Irvine, *Cable Structures*, 1981, chapter 1). Each rim is a circle with an axis and a sense: the way
//! the rope turns about the axis as it travels from its start to its end. The sense picks which of the two tangents
//! the rope takes, over the top or under.

use kn_math::DVec3;

/// A circle the rope runs on, in world coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle {
    /// Its centre.
    pub centre: DVec3,
    /// Its axis, a unit vector.
    pub axis: DVec3,
    /// The rope's centreline radius on it (the rim's radius plus half the rope's diameter), m.
    pub radius: f64,
    /// `1.0` when the rope turns positively about the axis (right hand) as it travels, else `-1.0`.
    pub sense: f64,
}

/// The most iterations of the two-circle tangent; each takes the error down by about the circles' radii over
/// their distance, so a few reach rounding.
const COMMON_ITERATIONS: usize = 24;

impl Circle {
    /// The unit radial direction of a world point, in the circle's plane.
    #[must_use]
    pub fn radial(&self, x: DVec3) -> DVec3 {
        let d = x - self.centre;
        let d = d - self.axis * d.dot(self.axis);
        d.normalize_or(self.axis.any_orthonormal_vector())
    }

    /// The rope's direction of travel where it lies on the rim at radial direction `r`.
    #[must_use]
    pub fn travel(&self, r: DVec3) -> DVec3 {
        (self.axis * self.sense).cross(r)
    }

    /// The point where a rope on this circle leaves it (`leaving`) heading straight for `p`, or arrives on it
    /// (`!leaving`) straight from `p`. A point `p` inside the circle (projected into its plane) has no tangent: the
    /// nearest point of the rim is returned.
    #[must_use]
    pub fn tangent(&self, p: DVec3, leaving: bool) -> DVec3 {
        let a = self.axis;
        let d = p - self.centre;
        let d = d - a * d.dot(a);
        let dist = d.length();
        let dh = d.normalize_or(a.any_orthonormal_vector());
        if dist <= self.radius {
            return self.centre + dh * self.radius;
        }
        // The tangent point's radial direction makes cos β = r / dist with the line to `p`; of its two sides, a
        // rope leaving towards `p` takes the one where its travel heads for `p`.
        let cb = self.radius / dist;
        let sb = kn_math::det::sqrt(kn_math::det::max(1.0 - cb * cb, 0.0));
        let side = if leaving { -self.sense } else { self.sense };
        self.centre + (dh * cb + a.cross(dh) * (side * sb)) * self.radius
    }

    /// The angle (rad, in `[0, 2π)`) the rope turns through on the rim, travelling from radial direction `from` to
    /// `to` in its sense. Points within [`GRAZE`] of each other are a rope grazing the rim: it wraps nothing (whole
    /// turns are counted apart). Their angle's rounding, a hair below zero, read as a turn less a hair, and a rope laid
    /// straight past a guide bar latched a capstan ratio of `e^{2πμ}` for good (the round 9 review, finding 7).
    #[must_use]
    pub fn wrap(&self, from: DVec3, to: DVec3) -> f64 {
        let s = signed_angle(from, to, self.axis * self.sense);
        if s < -GRAZE { s + core::f64::consts::TAU } else { kn_math::det::max(s, 0.0) }
    }
}

/// The arc (rad) below which a rope's arrival and departure points on a rim are one point, as found from two
/// tangents computed apart: a micrometre of rope on a metre's rim, a thousandth of the shortest span (`rope.rs`).
pub const GRAZE: f64 = 1e-6;

/// The angle from `from` to `to` about the unit axis `axis`, in `(-π, π]`.
#[must_use]
pub fn signed_angle(from: DVec3, to: DVec3, axis: DVec3) -> f64 {
    kn_math::det::atan2(from.cross(to).dot(axis), from.dot(to))
}

/// The common tangent of a rope leaving circle `a` and arriving on circle `b`, as its two tangent points. Found by
/// alternating the tangents from each circle to the other's last point, which converges geometrically while the
/// circles are apart (each tangent point moves by the other's motion times about their radius over the distance).
#[must_use]
pub fn common(a: &Circle, b: &Circle) -> (DVec3, DVec3) {
    let mut ta = a.centre;
    let mut tb = b.tangent(ta, false);
    let scale = (b.centre - a.centre).length() + a.radius + b.radius;
    for _ in 0..COMMON_ITERATIONS {
        let na = a.tangent(tb, true);
        let nb = b.tangent(na, false);
        let moved = (na - ta).length() + (nb - tb).length();
        ta = na;
        tb = nb;
        if moved <= scale * 1e-15 {
            break;
        }
    }
    (ta, tb)
}

#[cfg(test)]
mod tests;
