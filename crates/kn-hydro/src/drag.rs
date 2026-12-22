//! The drag of moving water on whatever shell is in it (`air-water-hydro.md` §4.2, item 4): form drag square to every
//! wetted face and friction along it, summed as the damping of the body's own motion.
//!
//! - **Form drag.** A flat plate held square to a stream feels `C ½ ρ u²` over its area with `C` = 1.17, the push on its
//!   face and the suction on its back together (S. F. Hoerner, *Fluid-Dynamic Drag*, 1965, ch. 3). Each face takes half
//!   of it by the water's speed square to itself, `u_n`, whichever way that runs, so a closed shell has a plate's drag
//!   from its two sides, and what the free surface leaves dry has none. By the same sum a cube has 1.17 (Hoerner: 1.05),
//!   a sphere 0.59 (0.47) and a long cylinder across the stream 0.78 (1.2, and 0.3 to 0.7 past its drag crisis).
//! - **Friction.** `½ ρ C_F |u_t| u_t` along each face, `C_F` the ITTC 1957 line at the shell's length and speed.
//!
//! Both are `−c(u) u` at each point of the shell, so their sum over the body's motion `(v, ω)` is `−D (v, ω)` with `D`
//! symmetric and positive semidefinite: a caller can take it implicitly, however light the body. The speed square to a
//! face runs linearly over it, so each wetted piece is cut where that speed changes sign and `|u_n|` with the arms is a
//! cubic on what is left, which a rule of six points (D. A. Dunavant, *Int. J. Numer. Meth. Eng.* 21, 1985: exact to the
//! fourth degree, its weights positive) sums exactly. Friction is read at the same points.
//!
//! A hull under way has its resistance along the keel from §4.2's regression instead. Counted [`ACROSS`] nothing here
//! acts along the body's x axis: what is left is the cross-flow drag of its drift, its yaw and its roll.

use kn_math::{DMat3, DQuat, DVec3, det};
use kn_units::Meters;

use crate::HydroMesh;
use crate::resist::{Water, friction_line};
use crate::wet::clip;

/// A flat plate's drag coefficient square to the stream, both its sides (Hoerner 1965, ch. 3).
pub const PLATE: f64 = 1.17;

/// The six-point rule's barycentric points and weights: each `(a, w)` stands for the three points `(1 − 2a, a, a)`.
const RULE: [(f64, f64); 2] =
    [(0.445_948_490_915_965, 0.223_381_589_678_011), (0.091_576_213_509_771, 0.109_951_743_655_322)];

/// How much of the drag along each of the body's axes is counted here, none to one: all of it, for any body at all, a
/// crate, a wreck or a car.
pub const WHOLE: DVec3 = DVec3::ONE;
/// None of it along the keel, the body's x axis: a hull whose resistance there is worked out on its own.
pub const ACROSS: DVec3 = DVec3::new(0.0, 1.0, 1.0);

/// Drag as the damping of a body's motion, its own axes, about its origin: the wrench on `(v, ω)` over the water is
/// `−[[linear, coupling], [couplingᵀ, angular]] (v, ω)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drag {
    /// N·s/m: force for the origin's velocity.
    pub linear: DMat3,
    /// N·s: force for the angular velocity.
    pub coupling: DMat3,
    /// N·m·s/rad: moment for the angular velocity.
    pub angular: DMat3,
}

impl Drag {
    /// None.
    pub const NONE: Self = Self { linear: DMat3::ZERO, coupling: DMat3::ZERO, angular: DMat3::ZERO };

    /// Adds `c` times the outer product of the unit motion `n` at `arm`: a drag `−c n (n · u)` on the point's velocity.
    pub fn add(&mut self, c: f64, n: DVec3, arm: DVec3) {
        let turn = arm.cross(n);
        self.linear += outer(n, n) * c;
        self.coupling += outer(n, turn) * c;
        self.angular += outer(turn, turn) * c;
    }

    /// The force and the moment that would hold the body at `(v, ω)` against it.
    #[must_use]
    pub fn hold(&self, velocity: DVec3, spin: DVec3) -> (DVec3, DVec3) {
        (self.linear * velocity + self.coupling * spin, self.coupling.transpose() * velocity + self.angular * spin)
    }
}

/// `a bᵀ`.
fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

/// The drag of `water` on `shell`, placed at `position` turned by `rotation` under a surface whose height at a point's
/// `(x, z)` is `surface`, moving over the water at `velocity` and turning at `spin` (body axes), `free` of it counted along
/// each axis ([`WHOLE`], [`ACROSS`]).
#[must_use]
pub fn drag(
    shell: &HydroMesh,
    (position, rotation): (DVec3, DQuat),
    surface: &impl Fn(DVec3) -> Meters,
    (velocity, spin): (DVec3, DVec3),
    (water, free): (&Water, DVec3),
) -> Drag {
    let mut sum = Drag::NONE;
    let speed = det::sqrt(velocity.length_squared() + (spin.length() * reach(shell)).powi(2));
    if speed <= 0.0 {
        return sum;
    }
    let half = 0.5 * water.density.value();
    let reynolds = water.density.value() * speed * 2.0 * reach(shell) / water.viscosity.value();
    let rub = half * friction_line(reynolds);
    for triangle in shell.triangles() {
        let depth = triangle.map(|v| {
            let at = position + rotation * v;
            surface(at).value() - at.y
        });
        for (v, _) in clip(triangle, depth).into_iter().flatten() {
            let [a, b, c] = v;
            let Some(n) = (b - a).cross(c - a).try_normalize() else { continue };
            let across = n * free;
            let square = v.map(|p| across.dot(velocity + spin.cross(p)));
            for side in [clip(v, square), clip(v, square.map(|s| -s))] {
                for (part, into) in side.into_iter().flatten() {
                    for (p, u, area) in points(part, into) {
                        sum.add(half * 0.5 * PLATE * u * area, across, p);
                    }
                }
            }
            // The face's own plane, less the keel's way: two directions across `n`.
            let along = n.any_orthonormal_vector();
            let plane = [along * free, n.cross(along) * free];
            for (p, _, area) in points(v, square) {
                let past = velocity + spin.cross(p);
                let past = (past - n * n.dot(past)).length();
                for t in plane {
                    sum.add(rub * past * area, t, p);
                }
            }
        }
    }
    sum
}

/// The furthest the shell reaches from its origin, m.
fn reach(shell: &HydroMesh) -> f64 {
    det::sqrt(shell.vertices().iter().map(|v| v.length_squared()).fold(0.0, det::max))
}

/// The rule's six points on `v`, the value there of what is `d` at its corners, and the area each stands for.
fn points([a, b, c]: [DVec3; 3], [da, db, dc]: [f64; 3]) -> impl Iterator<Item = (DVec3, f64, f64)> {
    let area = 0.5 * (b - a).cross(c - a).length();
    RULE.into_iter().flat_map(move |(s, w)| {
        let r = 1.0 - 2.0 * s;
        [[r, s, s], [s, r, s], [s, s, r]].map(|[x, y, z]| (a * x + b * y + c * z, da * x + db * y + dc * z, w * area))
    })
}

#[cfg(test)]
mod tests;
