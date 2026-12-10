//! The packed solver's passes over one constraint: warm start and soft projected Gauss-Seidel with and without
//! bias (Catto, "Solver2D", 2024). They are the general solver's contact rows (`world/solve.rs`) for two lone
//! bodies, written out: a constraint reads its two bodies once, solves its points in order (each normal, then its
//! two friction directions), and writes them back.

use kn_math::DVec3;
use kn_math::det::{clamp, max};

use super::STILL;
use super::constraint::{Constraint, Point, Row};
use super::state::BodyState;
use crate::world::solve::{Soft, speculative};

/// One side of a constraint, read into locals: a still side has no velocity and no inverse mass.
#[derive(Clone, Copy)]
struct End {
    v: DVec3,
    w: DVec3,
    dp: DVec3,
    dth: DVec3,
    inv_mass: f64,
}

impl End {
    fn load(i: u32, inv_mass: f64, state: &[BodyState]) -> Self {
        match usize::try_from(i).ok().and_then(|i| state.get(i)).filter(|_| i != STILL) {
            Some(s) => Self { v: s.v.get(), w: s.w.get(), dp: s.dp.get(), dth: s.dth.get(), inv_mass },
            None => Self { v: DVec3::ZERO, w: DVec3::ZERO, dp: DVec3::ZERO, dth: DVec3::ZERO, inv_mass: 0.0 },
        }
    }

    fn store_velocity(&self, i: u32, state: &[BodyState]) {
        if let Some(s) = usize::try_from(i).ok().and_then(|i| state.get(i)).filter(|_| i != STILL) {
            s.v.set(self.v);
            s.w.set(self.w);
        }
    }
}

/// A row's `J v`: the closing speed along `d`, `d · (v_b − v_a) + ω_b · (r_b × d) − ω_a · (r_a × d)`.
fn row_velocity(r: &Row, d: DVec3, a: &End, b: &End) -> f64 {
    d.dot(b.v - a.v) + b.w.dot(r.cb) - a.w.dot(r.ca)
}

/// An impulse `x` along a row: each side's velocity changes by `±d x / m` and `±I⁻¹ (r × d) x`.
fn push(r: &Row, d: DVec3, x: f64, a: &mut End, b: &mut End) {
    a.v -= d * (x * a.inv_mass);
    a.w -= r.ia * x;
    b.v += d * (x * b.inv_mass);
    b.w += r.ib * x;
}

impl Constraint {
    fn ends(&self, state: &[BodyState]) -> (End, End) {
        let [ma, mb] = self.inv_mass;
        (End::load(self.a, ma, state), End::load(self.b, mb, state))
    }

    /// Applies the kept impulses.
    pub(crate) fn warm_start(&self, state: &[BodyState]) {
        let (mut a, mut b) = self.ends(state);
        let dirs = [self.n, self.t[0], self.t[1]];
        for q in self.points.iter().take(self.used()) {
            for (r, d) in q.rows.iter().zip(dirs) {
                push(r, d, r.lambda, &mut a, &mut b);
            }
        }
        a.store_velocity(self.a, state);
        b.store_velocity(self.b, state);
    }

    /// One soft projected Gauss-Seidel pass over the points, with position correction (`bias`) or without: the
    /// normals first, then the friction with their impulses (Box2D v3's order). In the biased pass the bodies have
    /// not moved yet in this substep, so each separation is its start value, and every row is on the displacement
    /// the substep will make, `h J v + J ε` (the free motion's drift, which the exact integration adds to `h v`;
    /// [`Row::drift`]): the soft contact holds the positions the bodies will actually reach (Catto's soft step,
    /// "Solver2D", 2024, with the general solver's position projection, `world/project.rs`, folded into the row),
    /// and a sticking point stays put, where friction on `J v` alone let a box on a slope creep `½ g h² sin θ` a
    /// substep. The relaxing pass reads the separation the bodies reached.
    pub(crate) fn solve(&mut self, state: &[BodyState], h: f64, bias: bool, soft: Soft) {
        let (mut a, mut b) = self.ends(state);
        let (n, t, friction, used) = (self.n, self.t, self.friction, self.used());
        let fold = if bias { 1.0 / h } else { 0.0 };
        for q in self.points.iter_mut().take(used) {
            let s = if bias { q.s0 } else { separation(q, n, &a, &b) };
            let r = &mut q.rows[0];
            if r.mass != 0.0 {
                let (bias_v, soft) = speculative(s, h, bias, soft);
                let d = -r.mass * soft.mass_scale * (row_velocity(r, n, &a, &b) + r.drift * fold + bias_v)
                    - soft.impulse_scale * r.lambda;
                let new = max(r.lambda + d, 0.0);
                push(r, n, new - r.lambda, &mut a, &mut b);
                r.lambda = new;
            }
        }
        for q in self.points.iter_mut().take(used) {
            let [normal, t1, t2] = &mut q.rows;
            let limit = normal.lambda * friction;
            for (r, d) in [t1, t2].into_iter().zip(t) {
                if r.mass == 0.0 {
                    continue;
                }
                let vt = row_velocity(r, d, &a, &b) + r.drift * fold;
                let new = clamp(r.lambda - r.mass * vt, -limit, limit);
                push(r, d, new - r.lambda, &mut a, &mut b);
                r.lambda = new;
            }
        }
        a.store_velocity(self.a, state);
        b.store_velocity(self.b, state);
    }
}

/// The point's separation now: its start value plus how far each anchor has moved along the normal. An anchor
/// at offset `r` turned by `θ` moves by `θ × r + ½ θ × (θ × r)` (the rotation's series to second order; its error
/// is `|θ|³ |r| / 6`, 0.3 % of `r` at a quarter radian, the most a body turns in a substep), whose part along `n`
/// is `θ · (r × n) + ½ ((θ · n)(θ · r) − |θ|² (r · n))`.
fn separation(q: &Point, n: DVec3, a: &End, b: &End) -> f64 {
    let along = |e: &End, r: DVec3, c: DVec3| {
        let t = e.dth;
        n.dot(e.dp) + t.dot(c) + 0.5 * (t.dot(n) * t.dot(r) - t.dot(t) * r.dot(n))
    };
    let [normal, ..] = &q.rows;
    q.s0 + along(b, q.rb, normal.cb) - along(a, q.ra, normal.ca)
}
