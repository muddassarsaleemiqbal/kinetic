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
//! A shell does not change in its own axes, so what a face that is under water whole makes of each corner's speed is worked out once
//! ([`Face`]), and the speeds once a corner of the shell and not once a face. Only the faces the surface cuts are integrated afresh.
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
    let reach = shell.reach();
    let speed = det::sqrt(velocity.length_squared() + (spin.length() * reach).powi(2));
    if speed <= 0.0 {
        return Drag::NONE;
    }
    let half = 0.5 * water.density.value();
    let reynolds = water.density.value() * speed * 2.0 * reach / water.viscosity.value();
    let rub = half * friction_line(reynolds);
    let (mut held, mut rubbed) = (Held::NONE, Spread::default());
    // It rubs along the face's own plane, less the keel's way, `F (1 − n nᵀ) F`: along the body's own axes, `F²`, for all faces
    // together, less what that counts across this one.
    let mut add = |across: DVec3, pressed: &Spread, rubs: &Spread| {
        held.spread(&pressed.with(half * 0.5 * PLATE, rubs, -rub), across);
        rubbed = rubbed.with(1.0, rubs, rub);
    };
    let past: Vec<DVec3> = shell.vertices().iter().map(|&p| velocity + spin.cross(p)).collect();
    let of = |i: usize| Some((*shell.vertices().get(i)?, *past.get(i)?));
    for ((&[a, b, c], depth), face) in shell.corners().iter().zip(placed.depths(shell)).zip(shell.faces()) {
        if depth.iter().all(|&d| d <= 0.0) {
            continue;
        }
        let (Some((a, ua)), Some((b, ub)), Some((c, uc))) = (of(a), of(b), of(c)) else { continue };
        if depth.iter().all(|&d| d > 0.0) {
            let across = face.normal * free;
            let pressed = face.size([a, b, c], [ua, ub, uc].map(|u| across.dot(u)));
            add(across, &pressed, &rubs(face.normal, face.area, [a, b, c], [ua, ub, uc]));
            continue;
        }
        for (v, _) in clip([a, b, c], depth).into_iter().flatten() {
            let Some((n, area)) = facing(v) else { continue };
            let (across, past) = (n * free, v.map(|p| velocity + spin.cross(p)));
            add(across, &Spread::size(v, past.map(|u| across.dot(u)), area), &rubs(n, area, v, past));
        }
    }
    for axis in [DVec3::X, DVec3::Y, DVec3::Z] {
        held.spread(&rubbed, axis * free);
    }
    held.drag()
}

/// The speed along the face `v`, which faces `n`, of what runs past its corners at `past`, over its `area`: read at three points, each
/// two thirds of the way to a corner.
fn rubs(n: DVec3, area: f64, v: [DVec3; 3], past: [DVec3; 3]) -> Spread {
    let sixth = |[a, b, c]: [DVec3; 3]| (a + b + c) / 6.0;
    let (middle, mean, third) = (sixth(v), sixth(past), area / 3.0);
    let mut rubs = Spread::default();
    for (p, u) in v.into_iter().zip(past) {
        let u = mean + u * 0.5;
        let through = n.dot(u);
        rubs.add(det::sqrt(det::max(u.length_squared() - through * through, 0.0)) * third, middle + p * 0.5);
    }
    rubs
}

/// [`Drag`] as it is summed: each of its two symmetric blocks as its diagonal and what is across from `x`, `y` and `z`.
struct Held {
    linear: [DVec3; 2],
    coupling: DMat3,
    angular: [DVec3; 2],
}

impl Held {
    const NONE: Self = Self { linear: [DVec3::ZERO; 2], coupling: DMat3::ZERO, angular: [DVec3::ZERO; 2] };

    /// [`Drag::add`] along `n` for each point of `spread`: the arm's turn `t = p × n` is linear in `p`, so `Σ c t tᵀ` follows from
    /// `Σ c p pᵀ`.
    fn spread(&mut self, spread: &Spread, n: DVec3) {
        // `Σ c x t`, `Σ c y t` and `Σ c z t`.
        let [square, mixed] = spread.second;
        let x = DVec3::new(square.x, mixed.z, mixed.y).cross(n);
        let y = DVec3::new(mixed.z, square.y, mixed.x).cross(n);
        let z = DVec3::new(mixed.y, mixed.x, square.z).cross(n);
        self.angular[0] += DVec3::new(y.x * n.z - z.x * n.y, z.y * n.x - x.y * n.z, x.z * n.y - y.z * n.x);
        self.angular[1] += DVec3::new(z.z * n.x - x.z * n.z, y.z * n.z - z.z * n.y, y.y * n.z - z.y * n.y);
        self.coupling += outer(n, spread.first.cross(n));
        let along = n * spread.sum;
        self.linear[0] += along * n;
        self.linear[1] += DVec3::new(along.y * n.z, along.z * n.x, along.x * n.y);
    }

    fn drag(&self) -> Drag {
        let whole = |[own, mixed]: [DVec3; 2]| {
            DMat3::from_cols(
                DVec3::new(own.x, mixed.z, mixed.y),
                DVec3::new(mixed.z, own.y, mixed.x),
                DVec3::new(mixed.y, mixed.x, own.z),
            )
        };
        Drag { linear: whole(self.linear), coupling: self.coupling, angular: whole(self.angular) }
    }
}

/// A triangle of a shell, in the shell's own axes: which way it faces, its area, and what a speed of one at each corner, falling
/// straight to nothing at the other two, spreads over it.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Face {
    normal: DVec3,
    area: f64,
    corners: [Spread; 3],
}

impl Face {
    /// `v`'s; one with no area takes no drag.
    pub(crate) fn new(v: [DVec3; 3]) -> Self {
        let (normal, area) = facing(v).unwrap_or((DVec3::ZERO, 0.0));
        let corners = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]].map(|u| Spread::linear(v, u, area));
        Self { normal, area, corners }
    }

    /// [`Spread::size`] over the whole of it, its corners at `v`.
    fn size(&self, v: [DVec3; 3], u: [f64; 3]) -> Spread {
        let [a, b, c] = u;
        let way = if a >= 0.0 && b >= 0.0 && c >= 0.0 {
            1.0
        } else if a <= 0.0 && b <= 0.0 && c <= 0.0 {
            -1.0
        } else {
            return Spread::size(v, u, self.area);
        };
        let [at_a, at_b, at_c] = &self.corners;
        at_a.with(a * way, at_b, b * way).with(1.0, at_c, c * way)
    }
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

#[cfg(test)]
mod tests;
