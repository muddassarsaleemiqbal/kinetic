//! A free body's spin about its axis of symmetry (#81): the part of its turn that changes nothing it presents.

use kn_math::DVec3;

use crate::Link;

/// How far two principal moments may differ, as a share of the largest, and still be the same.
const SAME: f64 = 1e-9;

impl Link {
    /// Its axis of symmetry in its own axes: the principal axis whose moment differs from the other two when those
    /// two agree (a disc, a wheel, a shaft, a cylinder). `Some(DVec3::ZERO)` when all three agree (a sphere, a cube's
    /// inertia), `None` when all three differ.
    #[must_use]
    pub fn symmetry_axis(&self) -> Option<DVec3> {
        let i = self.inertia;
        let scale = kn_math::det::max(i.x, kn_math::det::max(i.y, i.z));
        let same = |a: f64, b: f64| (a - b).abs() <= SAME * scale;
        match (same(i.y, i.z), same(i.x, i.z), same(i.x, i.y)) {
            (true, true, _) | (true, _, true) | (_, true, true) => Some(DVec3::ZERO),
            (true, _, _) => Some(DVec3::X),
            (_, true, _) => Some(DVec3::Y),
            (_, _, true) => Some(DVec3::Z),
            _ => None,
        }
    }

    /// A free body turning at `w` (world): the rate at which its axis of symmetry moves (rad/s), and the nutation
    /// rate its spin about that axis gives its motion across it, `ν = I_s |ω_s| / I_t` (the torque-free symmetric
    /// top: the axis cones about the fixed angular momentum at `|L| / I_t`, Goldstein, *Classical Mechanics*, 3rd
    /// ed., section 5.6; a top's spin couples its transverse motion at this rate as a rotor's does its carrier's,
    /// [`Link::wobble`]).
    ///
    /// A body of equal moments about two axes presents the same inertia, and a round side about that axis the same
    /// surface, at every angle of spin, so only the first rate moves what its rows and its dynamics are linearised
    /// about; the second is the oscillation a step must resolve. A body of three different moments: its whole rate,
    /// and none. One of three equal moments: none and none (its inertia is the same about every axis).
    #[must_use]
    pub fn free_turn(&self, w: DVec3) -> (f64, f64) {
        let Some(axis) = self.symmetry_axis() else { return (w.length(), 0.0) };
        if axis == DVec3::ZERO {
            return (0.0, 0.0);
        }
        let own = self.pose.rotation.inverse() * w;
        let spin = own.dot(axis);
        let across = (own - axis * spin).length();
        let i = self.inertia;
        let (spin_i, across_i) = if axis.x > 0.0 {
            (i.x, i.y)
        } else if axis.y > 0.0 {
            (i.y, i.x)
        } else {
            (i.z, i.x)
        };
        let nu = if across_i > 0.0 { spin_i * spin.abs() / across_i } else { f64::INFINITY };
        (across, nu)
    }

    /// Whether a point `centre` (its own axes, from its centre of mass) lies on its axis of symmetry, to rounding:
    /// a round side whose centre of curvature is there meets another surface at the same place whatever its angle
    /// of spin (`kn-constraint`, `View::separation`). With three equal moments, only its centre of mass.
    #[must_use]
    pub fn on_symmetry_axis(&self, centre: DVec3) -> bool {
        let Some(axis) = self.symmetry_axis() else { return false };
        let off = centre - axis * centre.dot(axis);
        off.length() <= 1e-9 * kn_math::det::max(centre.length(), 1.0)
    }
}
