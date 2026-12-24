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
use crate::wet::{Placed, clip};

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

    /// [`Drag::add`] along `n` for each point of `spread`, each times `c`: the arm's turn `p × n` is linear in `p`.
    fn spread(&mut self, spread: &Spread, c: f64, n: DVec3) {
        let [square, mixed] = spread.second;
        let second = DMat3::from_cols(
            DVec3::new(square.x, mixed.z, mixed.y),
            DVec3::new(mixed.z, square.y, mixed.x),
            DVec3::new(mixed.y, mixed.x, square.z),
        );
        // `p × n` is `turn · p`.
        let turn = DMat3::from_cols(DVec3::X.cross(n), DVec3::Y.cross(n), DVec3::Z.cross(n));
        self.linear += outer(n, n) * (c * spread.sum);
        self.coupling += outer(n, spread.first.cross(n)) * c;
        self.angular += turn * second * turn.transpose() * c;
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
    placed: (DVec3, DQuat),
    surface: &impl Fn(DVec3) -> Meters,
    motion: (DVec3, DVec3),
    of: (&Water, DVec3),
) -> Drag {
    drag_at(&Placed::new(shell, placed, surface), shell, motion, of)
}

/// [`drag`] where the shell is `placed` already.
#[must_use]
pub fn drag_at(
    placed: &Placed,
    shell: &HydroMesh,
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
    for (triangle, depth) in shell.triangles().zip(placed.depths(shell)) {
        for (v, _) in clip(triangle, depth).into_iter().flatten() {
            let [a, b, c] = v;
            let Some(n) = (b - a).cross(c - a).try_normalize() else { continue };
            let across = n * free;
            let into = |p: DVec3| across.dot(velocity + spin.cross(p));
            let square @ [x, y, z] = [into(a), into(b), into(c)];
            let mut pressed = Spread::default();
            for side in [square, [-x, -y, -z]] {
                for (part, into) in clip(v, side).into_iter().flatten() {
                    for (p, u, area) in points(part, into) {
                        pressed.add(u * area, p);
                    }
                }
            }
            sum.spread(&pressed, half * 0.5 * PLATE, across);
            // The face's own plane, less the keel's way: two directions across `n`.
            let along = n.any_orthonormal_vector();
            let mut rubbed = Spread::default();
            for (p, _, area) in points(v, square) {
                let past = velocity + spin.cross(p);
                rubbed.add((past - n * n.dot(past)).length() * area, p);
            }
            for t in [along * free, n.cross(along) * free] {
                sum.spread(&rubbed, rub, t);
            }
        }
    }
    sum
}

/// Damping spread over a face: its sum, its first and its second moments. The points of one face all push one way, so that what each does to the
/// whole body need not be worked out apart.
#[derive(Clone, Copy, Debug, Default)]
struct Spread {
    sum: f64,
    first: DVec3,
    /// `Σ c x²`, `Σ c y²`, `Σ c z²`, then `Σ c y z`, `Σ c z x` and `Σ c x y`.
    second: [DVec3; 2],
}

impl Spread {
    /// Adds `c` at `at`.
    fn add(&mut self, c: f64, at: DVec3) {
        let first = at * c;
        self.sum += c;
        self.first += first;
        self.second[0] += first * at;
        self.second[1] += DVec3::new(first.y * at.z, first.z * at.x, first.x * at.y);
    }
}

/// The furthest the shell reaches from its origin, m.
fn reach(shell: &HydroMesh) -> f64 {
    det::sqrt(shell.vertices().iter().map(|v| v.length_squared()).fold(0.0, det::max))
}

/// The rule's six points on `v`, the value there of what is `d` at its corners, and the area each stands for.
fn points([a, b, c]: [DVec3; 3], [da, db, dc]: [f64; 3]) -> [(DVec3, f64, f64); 6] {
    let area = 0.5 * (b - a).cross(c - a).length();
    // `(1 − 2 s) a + s b + s c` is `s (a + b + c) + (1 − 3 s) a`.
    let (whole, sum) = (a + b + c, da + db + dc);
    let three = |s: f64, w: f64| {
        let (near, value, own, w) = (whole * s, sum * s, 1.0 - 3.0 * s, w * area);
        let at = |p: DVec3, d: f64| (near + p * own, value + d * own, w);
        [at(a, da), at(b, db), at(c, dc)]
    };
    let [(s, w), (t, u)] = RULE;
    let ([p, q, r], [x, y, z]) = (three(s, w), three(t, u));
    [p, q, r, x, y, z]
}

#[cfg(test)]
mod tests;
