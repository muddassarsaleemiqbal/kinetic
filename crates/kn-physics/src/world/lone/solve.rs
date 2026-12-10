//! The packed solver's passes over one constraint: warm start, soft projected Gauss-Seidel with and without bias
//! (Catto, "Solver2D", 2024), and the position projection of the pushing points (Cline & Pai, ICRA 2003). They are
//! the general solver's contact rows (`world/solve.rs`, `world/project.rs`) for two lone bodies, written out: a
//! constraint reads its two bodies once, solves its points in order (each normal, then its two friction
//! directions), and writes them back.

use kn_math::det::{clamp, max};
use kn_math::{DMat3, DVec3};

use super::STILL;
use super::constraint::{Constraint, Point, tangents};
use super::state::{BodyMass, BodyState};
use crate::world::solve::{Soft, speculative};

/// One side of a constraint, read into locals: a still side has no velocity and no inverse mass.
#[derive(Clone, Copy)]
struct End {
    v: DVec3,
    w: DVec3,
    dp: DVec3,
    dth: DVec3,
    inv_mass: f64,
    inv_inertia: DMat3,
}

impl End {
    const STILL: Self = Self {
        v: DVec3::ZERO,
        w: DVec3::ZERO,
        dp: DVec3::ZERO,
        dth: DVec3::ZERO,
        inv_mass: 0.0,
        inv_inertia: DMat3::ZERO,
    };

    fn load(i: u32, state: &[BodyState], mass: &[BodyMass]) -> Self {
        let found = usize::try_from(i).ok().and_then(|i| state.get(i).zip(mass.get(i)));
        match found {
            Some((s, m)) if i != STILL => Self {
                v: s.v.get(),
                w: s.w.get(),
                dp: s.dp.get(),
                dth: s.dth.get(),
                inv_mass: m.inv_mass,
                inv_inertia: m.inv_inertia,
            },
            _ => Self::STILL,
        }
    }

    fn store_velocity(&self, i: u32, state: &[BodyState]) {
        if let Some(s) = usize::try_from(i).ok().and_then(|i| state.get(i)).filter(|_| i != STILL) {
            s.v.set(self.v);
            s.w.set(self.w);
        }
    }

    fn store_displacement(&self, i: u32, state: &[BodyState]) {
        if let Some(s) = usize::try_from(i).ok().and_then(|i| state.get(i)).filter(|_| i != STILL) {
            s.dp.set(self.dp);
            s.dth.set(self.dth);
        }
    }

    /// The velocity of the body point at offset `r`.
    fn at(&self, r: DVec3) -> DVec3 {
        self.v + self.w.cross(r)
    }

    /// An impulse `p` at offset `r`.
    fn push(&mut self, p: DVec3, r: DVec3) {
        self.v += p * self.inv_mass;
        self.w += self.inv_inertia * r.cross(p);
    }
}

impl Constraint {
    fn ends(&self, state: &[BodyState], mass: &[BodyMass]) -> (End, End) {
        (End::load(self.a, state, mass), End::load(self.b, state, mass))
    }

    /// Applies the kept impulses.
    pub(crate) fn warm_start(&self, state: &[BodyState], mass: &[BodyMass]) {
        let (mut a, mut b) = self.ends(state, mass);
        for q in self.points.iter().take(self.count) {
            let [t1, t2] = tangents(q.n);
            let p = q.n * q.lambda_n + t1 * q.lambda_t[0] + t2 * q.lambda_t[1];
            a.push(-p, q.ra);
            b.push(p, q.rb);
        }
        a.store_velocity(self.a, state);
        b.store_velocity(self.b, state);
    }

    /// One soft projected Gauss-Seidel pass over the points, with position correction (`bias`) or without. In
    /// the biased pass the bodies have not moved yet in this substep, so each separation is its start value.
    pub(crate) fn solve(&mut self, state: &[BodyState], mass: &[BodyMass], h: f64, bias: bool, soft: Soft) {
        let (mut a, mut b) = self.ends(state, mass);
        let friction = self.friction;
        for q in self.points.iter_mut().take(self.count) {
            if q.mass_n != 0.0 {
                let s = if bias { q.s0 } else { separation(q, &a, &b) };
                let (bias_v, soft) = speculative(s, h, bias, soft);
                let d = -q.mass_n * soft.mass_scale * (normal_velocity(q, &a, &b) + bias_v)
                    - soft.impulse_scale * q.lambda_n;
                let new = max(q.lambda_n + d, 0.0);
                push_normal(q, &mut a, &mut b, new - q.lambda_n);
                q.lambda_n = new;
            }
            let limit = q.lambda_n * friction;
            for ((t, mass_t), lambda) in tangents(q.n).iter().zip(q.mass_t).zip(q.lambda_t.iter_mut()) {
                if mass_t == 0.0 {
                    continue;
                }
                let vt = (b.at(q.rb) - a.at(q.ra)).dot(*t);
                let new = clamp(*lambda - mass_t * vt, -limit, limit);
                let p = *t * (new - *lambda);
                *lambda = new;
                a.push(-p, q.ra);
                b.push(p, q.rb);
            }
        }
        a.store_velocity(self.a, state);
        b.store_velocity(self.b, state);
    }

    /// Sets each pushing point's projection target, where its velocity takes it: `s₀ + h v`.
    pub(crate) fn set_targets(&mut self, state: &[BodyState], mass: &[BodyMass], h: f64) {
        let (a, b) = self.ends(state, mass);
        for q in self.points.iter_mut().take(self.count) {
            q.target = (q.lambda_n > 0.0 && q.mass_n > 0.0).then(|| q.s0 + h * normal_velocity(q, &a, &b));
        }
    }

    /// One position pass: moves each pushing point's bodies so its separation reaches its target.
    pub(crate) fn project(&self, state: &[BodyState], mass: &[BodyMass]) {
        let (mut a, mut b) = self.ends(state, mass);
        for q in self.points.iter().take(self.count) {
            let Some(target) = q.target else { continue };
            let y = -q.mass_n * (separation(q, &a, &b) - target);
            a.dp -= q.n * (y * a.inv_mass);
            a.dth -= q.ia * y;
            b.dp += q.n * (y * b.inv_mass);
            b.dth += q.ib * y;
        }
        a.store_displacement(self.a, state);
        b.store_displacement(self.b, state);
    }
}

/// The normal row's `J v`: the closing speed along the normal, `n · (v_b − v_a) + ω_b · (r_b × n) − ω_a · (r_a × n)`.
fn normal_velocity(q: &Point, a: &End, b: &End) -> f64 {
    q.n.dot(b.v - a.v) + b.w.dot(q.cb) - a.w.dot(q.ca)
}

/// A normal impulse `d`: each side's velocity changes by `±n d / m` and `±I⁻¹ (r × n) d`.
fn push_normal(q: &Point, a: &mut End, b: &mut End, d: f64) {
    a.v -= q.n * (d * a.inv_mass);
    a.w -= q.ia * d;
    b.v += q.n * (d * b.inv_mass);
    b.w += q.ib * d;
}

/// The point's separation now: its start value plus how far each anchor has moved along the normal. An anchor
/// at offset `r` turned by `θ` moves by `θ × r + ½ θ × (θ × r)` (the rotation's series to second order; its error
/// is `|θ|³ |r| / 6`, 0.3 % of `r` at a quarter radian, the most a body turns in a substep), whose part along `n`
/// is `θ · (r × n) + ½ ((θ · n)(θ · r) − |θ|² (r · n))`.
fn separation(q: &Point, a: &End, b: &End) -> f64 {
    let along = |e: &End, r: DVec3, c: DVec3| {
        let t = e.dth;
        q.n.dot(e.dp) + t.dot(c) + 0.5 * (t.dot(q.n) * t.dot(r) - t.dot(t) * r.dot(q.n))
    };
    q.s0 + along(b, q.rb, q.cb) - along(a, q.ra, q.ca)
}
