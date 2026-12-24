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
//! cubic on what is left, whose integral is worked out by hand. Friction is read at three points, each two thirds of the way
//! to a corner, which is right for a speed that is the same all over a face, and pulls back whatever the speed is.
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

    /// [`Drag::add`] along `n` for each point of `spread`: the arm's turn `p × n` is linear in `p`.
    fn spread(&mut self, spread: &Spread, n: DVec3) {
        let [square, mixed] = spread.second;
        let second = DMat3::from_cols(
            DVec3::new(square.x, mixed.z, mixed.y),
            DVec3::new(mixed.z, square.y, mixed.x),
            DVec3::new(mixed.y, mixed.x, square.z),
        );
        // `p × n` is `turn · p`.
        let turn = DMat3::from_cols(DVec3::X.cross(n), DVec3::Y.cross(n), DVec3::Z.cross(n));
        self.linear += outer(n, n) * spread.sum;
        self.coupling += outer(n, spread.first.cross(n));
        self.angular += turn * second * turn.transpose();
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
    let mut rubbed = Spread::default();
    for (triangle, depth) in shell.triangles().zip(placed.depths(shell)) {
        for (v, _) in clip(triangle, depth).into_iter().flatten() {
            let Some((n, area)) = facing(v) else { continue };
            let across = n * free;
            let mut rubs = Spread::default();
            let [a, b, c] = v;
            let third = area / 3.0;
            for p in [a, b, c] {
                let p = (a + b + c) / 6.0 + p * 0.5;
                let past = velocity + spin.cross(p);
                let through = n.dot(past);
                rubs.add(det::sqrt(det::max(past.length_squared() - through * through, 0.0)) * third, p);
            }
            let pressed = Spread::size(v, [a, b, c].map(|p| across.dot(velocity + spin.cross(p))), area);
            // It rubs along the face's own plane, less the keel's way, `F (1 − n nᵀ) F`: along the body's own axes, `F²`, for
            // all faces together, less what that counts across this one.
            sum.spread(&pressed.with(half * 0.5 * PLATE, &rubs, -rub), across);
            rubbed = rubbed.with(1.0, &rubs, rub);
        }
    }
    for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
        sum.spread(&rubbed, axis * free);
    }
    sum
}

/// Which way `v` faces, and its area; none for one with no area.
fn facing([a, b, c]: [DVec3; 3]) -> Option<(DVec3, f64)> {
    let twice = (b - a).cross(c - a);
    let size = twice.length();
    (size > 0.0).then(|| (twice / size, 0.5 * size))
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

    /// `a` times this and `b` times `other`.
    fn with(&self, a: f64, other: &Self, b: f64) -> Self {
        let ([s, t], [u, v]) = (self.second, other.second);
        Self {
            sum: self.sum * a + other.sum * b,
            first: self.first * a + other.first * b,
            second: [s * a + u * b, t * a + v * b],
        }
    }

    /// `v`, of `area`, with `u` at its corners running straight over it.
    fn linear([a, b, c]: [DVec3; 3], [u, v, w]: [f64; 3], area: f64) -> Self {
        // `∫ λ_i λ_j λ_k` is `A/60` for three corners apart, twice that for two the same and six times for one alone.
        let round = |p: DVec3| DVec3::new(p.y, p.z, p.x);
        let (sum, all) = (u + v + w, a + b + c);
        let (pa, pb, pc) = (a * u, b * v, c * w);
        let own = pa + pb + pc;
        // `∫ u p q` for the axes of `p` beside those of `q`, which has these corners.
        let second = |[qa, qb, qc]: [DVec3; 3]| {
            let (every, theirs) = (qa + qb + qc, qa * u + qb * v + qc * w);
            let alone = pa * qa + pb * qb + pc * qc;
            (all * every + a * qa + b * qb + c * qc) * sum + own * every + all * theirs + alone * 2.0
        };
        let (square, xy) = (second([a, b, c]), second([round(a), round(b), round(c)]));
        Self {
            sum: sum * area / 3.0,
            first: (all * sum + own) * (area / 12.0),
            // `y z`, `z x`, `x y`, from `x y`, `y z`, `z x`.
            second: [square * (area / 60.0), round(xy) * (area / 60.0)],
        }
    }

    /// `v`, of `area`, with the size of what is `u` at its corners: twice what the part has where it is above nothing, less the
    /// whole.
    fn size(v: [DVec3; 3], u: [f64; 3], area: f64) -> Self {
        let [a, b, c] = u;
        if a >= 0.0 && b >= 0.0 && c >= 0.0 {
            return Self::linear(v, u, area);
        }
        let whole = Self::linear(v, [-a, -b, -c], area);
        if a <= 0.0 && b <= 0.0 && c <= 0.0 {
            return whole;
        }
        clip(v, u).into_iter().flatten().fold(whole, |sum, (part, u)| {
            facing(part).map_or(sum, |(_, area)| sum.with(1.0, &Self::linear(part, u, area), 2.0))
        })
    }
}

/// The furthest the shell reaches from its origin, m.
fn reach(shell: &HydroMesh) -> f64 {
    det::sqrt(shell.vertices().iter().map(|v| v.length_squared()).fold(0.0, det::max))
}

#[cfg(test)]
mod tests;
