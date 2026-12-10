//! The packed solver's passes over a bundle of four constraints: warm start and soft projected Gauss-Seidel with
//! and without bias (Catto, "Solver2D", 2024). They are the general solver's contact rows (`world/solve.rs`) for
//! two lone bodies, written out and worked four constraints at once: a bundle reads its bodies once, solves its
//! points in order (each normal, then its two friction directions), and writes them back. A lane's arithmetic is
//! the scalar rows' in the same order, so each constraint's result does not depend on its lane or its neighbours.

use kn_math::DVec3;

use super::STILL;
use super::bundle::{Bundle, MAX_POINTS, Point, Terms};
use super::state::BodyState;
use super::wide::{LANES, Mask, WSym, WVec, Wide};
use crate::world::solve::{MAX_PUSH, Soft};

/// The two sides of each lane, read into registers: a still side has no velocity and no inverse mass.
#[derive(Clone, Copy)]
struct Ends {
    va: WVec,
    wa: WVec,
    vb: WVec,
    wb: WVec,
    dpa: WVec,
    dtha: WVec,
    dpb: WVec,
    dthb: WVec,
    ima: Wide,
    imb: Wide,
}

/// A packed body's state, if the index names one.
fn body(i: u32, state: &[BodyState]) -> Option<&BodyState> {
    if i == STILL { None } else { usize::try_from(i).ok().and_then(|i| state.get(i)) }
}

impl Ends {
    /// Reads each lane's bodies: their velocities, and their displacements when `positions`. Each side is read
    /// into lane arrays first and made a vector once: setting a vector's lanes one by one went through memory.
    #[inline(always)]
    fn load(c: &Bundle, state: &[BodyState], positions: bool) -> Self {
        let side = |ids: &[u32; LANES], inv_mass: Wide| {
            let mut v = [DVec3::ZERO; LANES];
            let mut w = [DVec3::ZERO; LANES];
            let mut dp = [DVec3::ZERO; LANES];
            let mut dth = [DVec3::ZERO; LANES];
            let mut im = [0.0; LANES];
            for (lane, (&i, m)) in ids.iter().zip(inv_mass.lanes()).enumerate() {
                let Some(s) = body(i, state) else { continue };
                let slots = (v.get_mut(lane), w.get_mut(lane), im.get_mut(lane));
                if let (Some(v), Some(w), Some(im)) = slots {
                    (*v, *w, *im) = (s.v.get(), s.w.get(), m);
                }
                if positions && let (Some(dp), Some(dth)) = (dp.get_mut(lane), dth.get_mut(lane)) {
                    (*dp, *dth) = (s.dp.get(), s.dth.get());
                }
            }
            (WVec::new(v), WVec::new(w), WVec::new(dp), WVec::new(dth), Wide::new(im))
        };
        let (va, wa, dpa, dtha, ima) = side(&c.a, c.inv_mass[0]);
        let (vb, wb, dpb, dthb, imb) = side(&c.b, c.inv_mass[1]);
        Self { va, wa, vb, wb, dpa, dtha, dpb, dthb, ima, imb }
    }

    /// Writes each lane's velocities back to its bodies.
    #[inline(always)]
    fn store(&self, c: &Bundle, state: &[BodyState]) {
        let sides = [(&c.a, self.va.lanes(), self.wa.lanes()), (&c.b, self.vb.lanes(), self.wb.lanes())];
        for (ids, v, w) in sides {
            for ((&i, v), w) in ids.iter().zip(v).zip(w) {
                if let Some(s) = body(i, state) {
                    s.v.set(v);
                    s.w.set(w);
                }
            }
        }
    }

    /// A row's `J v`: the closing speed along `d`, `d · (v_b − v_a) + ω_b · (r_b × d) − ω_a · (r_a × d)`.
    #[inline(always)]
    fn row_velocity(&self, r: &Terms, d: WVec) -> Wide {
        d.dot(self.vb - self.va) + self.wb.dot(r.cb) - self.wa.dot(r.ca)
    }

    /// An impulse `x` along a row, in the lanes `on`: each side's velocity changes by `±d x / m` and
    /// `±I⁻¹ (r × d) x`.
    #[inline(always)]
    fn push(&mut self, r: &Terms, d: WVec, x: Wide, on: Mask) {
        let va = self.va - d.scale(x * self.ima);
        let wa = self.wa - r.ia.scale(x);
        let vb = self.vb + d.scale(x * self.imb);
        let wb = self.wb + r.ib.scale(x);
        self.va = WVec::select(on, va, self.va);
        self.wa = WVec::select(on, wa, self.wa);
        self.vb = WVec::select(on, vb, self.vb);
        self.wb = WVec::select(on, wb, self.wb);
    }
}

impl Bundle {
    /// Applies the kept impulses.
    pub(crate) fn warm_start(&self, state: &[BodyState]) {
        let mut e = Ends::load(self, state, false);
        let dirs = self.dirs();
        for (k, q) in self.points.iter().enumerate().take(self.used()) {
            let on = self.has(k);
            for (&lambda, d) in q.lambda.iter().zip(dirs) {
                e.push(&terms(&self.inv_inertia, q, d), d, lambda, on);
            }
        }
        e.store(self, state);
    }

    /// One soft projected Gauss-Seidel pass over the points, with position correction (`bias`) or without: the
    /// normals first, then the friction with their impulses (Box2D v3's order). In the biased pass the bodies have
    /// not moved yet in this substep, so each separation is its start value, and every row is on the displacement
    /// the substep will make, `h J v + J ε` (the free motion's drift, which the exact integration adds to `h v`;
    /// [`Point::drift`]): the soft contact holds the positions the bodies will actually reach (Catto's soft step,
    /// "Solver2D", 2024, with the general solver's position projection, `world/project.rs`, folded into the row),
    /// and a sticking point stays put, where friction on `J v` alone let a box on a slope creep `½ g h² sin θ` a
    /// substep. The relaxing pass reads the separation the bodies reached.
    pub(crate) fn solve(&mut self, state: &[BodyState], h: f64, bias: bool, soft: Soft) {
        if bias { self.pass::<true>(state, h, soft) } else { self.pass::<false>(state, h, soft) }
    }

    /// [`Bundle::solve`], compiled once with and once without the bias.
    fn pass<const BIAS: bool>(&mut self, state: &[BodyState], h: f64, soft: Soft) {
        let mut e = Ends::load(self, state, !BIAS);
        let used = self.used();
        let has: [Mask; MAX_POINTS] = core::array::from_fn(|k| self.has(k));
        let Self { friction, inv_inertia, n, t: [t1, t2], points, .. } = self;
        let (n, t1, t2, friction) = (*n, *t1, *t2, *friction);
        let fold = Wide::splat(if BIAS { 1.0 / h } else { 0.0 });
        for (q, &on) in points.iter_mut().zip(&has).take(used) {
            let live = on.and(q.mass[0].ne(Wide::ZERO));
            if !live.any() {
                continue;
            }
            let r = terms(inv_inertia, q, n);
            let s = if BIAS { q.s0 } else { separation(q, &r, n, &e) };
            let (bias_v, mass_scale, impulse_scale) = speculative(s, h, BIAS, soft);
            let lambda = q.lambda[0];
            let d =
                -q.mass[0] * mass_scale * (e.row_velocity(&r, n) + q.drift[0] * fold + bias_v) - impulse_scale * lambda;
            let new = (lambda + d).max(Wide::ZERO);
            e.push(&r, n, new - lambda, live);
            q.lambda[0] = Wide::select(live, new, lambda);
        }
        for (q, &on) in points.iter_mut().zip(&has).take(used) {
            let limit = q.lambda[0] * friction;
            for (j, d) in [(1, t1), (2, t2)] {
                let (Some(&mass), Some(&drift), Some(&lambda)) = (q.mass.get(j), q.drift.get(j), q.lambda.get(j))
                else {
                    continue;
                };
                let live = on.and(mass.ne(Wide::ZERO));
                if !live.any() {
                    continue;
                }
                let r = terms(inv_inertia, q, d);
                let vt = e.row_velocity(&r, d) + drift * fold;
                let new = (lambda - mass * vt).max(-limit).min(limit);
                e.push(&r, d, new - lambda, live);
                if let Some(l) = q.lambda.get_mut(j) {
                    *l = Wide::select(live, new, lambda);
                }
            }
        }
        e.store(self, state);
    }
}

/// A point's row along `d`: its angular terms and responses.
#[inline(always)]
fn terms(inv_inertia: &[WSym; 2], q: &Point, d: WVec) -> Terms {
    let (ca, cb) = (q.ra.cross(d), q.rb.cross(d));
    Terms { ca, cb, ia: inv_inertia[0].mul(ca), ib: inv_inertia[1].mul(cb) }
}

/// A speculative contact's target speed and softness, lane by lane, as `world::solve::speculative` gives them: a
/// gap is closed at most to touching within the substep (rigid), an overlap is pushed out softly in the biased pass
/// (at most [`MAX_PUSH`]) and not at all in the relaxing one.
#[inline(always)]
fn speculative(c: Wide, h: f64, bias: bool, soft: Soft) -> (Wide, Wide, Wide) {
    let open = c.gt(Wide::ZERO);
    let gap = c.div(h);
    let (one, zero) = (Wide::splat(1.0), Wide::ZERO);
    if bias {
        let push = (Wide::splat(soft.bias_rate) * c).max(Wide::splat(-MAX_PUSH));
        (
            Wide::select(open, gap, push),
            Wide::select(open, one, Wide::splat(soft.mass_scale)),
            Wide::select(open, zero, Wide::splat(soft.impulse_scale)),
        )
    } else {
        (Wide::select(open, gap, zero), one, zero)
    }
}

/// The point's separation now: its start value plus how far each anchor has moved along the normal. An anchor
/// at offset `r` turned by `θ` moves by `θ × r + ½ θ × (θ × r)` (the rotation's series to second order; its error
/// is `|θ|³ |r| / 6`, 0.3 % of `r` at a quarter radian, the most a body turns in a substep), whose part along `n`
/// is `θ · (r × n) + ½ ((θ · n)(θ · r) − |θ|² (r · n))`.
#[inline(always)]
fn separation(q: &Point, normal: &Terms, n: WVec, e: &Ends) -> Wide {
    let along = |dp: WVec, t: WVec, r: WVec, c: WVec| {
        n.dot(dp) + t.dot(c) + Wide::splat(0.5) * (t.dot(n) * t.dot(r) - t.dot(t) * r.dot(n))
    };
    q.s0 + along(e.dpb, e.dthb, q.rb, normal.cb) - along(e.dpa, e.dtha, q.ra, normal.ca)
}
