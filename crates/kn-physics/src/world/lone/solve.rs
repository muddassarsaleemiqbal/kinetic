//! The packed solver's passes over a bundle of four constraints: warm start and soft projected Gauss-Seidel with
//! and without bias (Catto, "Solver2D", 2024). They are the general solver's contact rows (`world/solve.rs`) for
//! two lone bodies, written out and worked four constraints at once, each in its contact frame (`bundle.rs`): a
//! bundle reads its bodies once into each lane's frame, solves its points in order (each normal, then its two
//! friction directions), and adds what the impulses changed back in world axes. Lanes never mix, so each
//! constraint's result does not depend on its lane or its neighbours.

use kn_math::DVec3;

use super::STILL;
use super::bundle::{AXES, Arm, Bundle, MAX_POINTS, Point};
use super::state::BodyState;
use super::wide::{Frame, LANES, Mask, WSym, WVec, Wide, part, part_mut};
use crate::world::solve::{MAX_PUSH, Soft};

/// The two sides of each lane, read into registers in the lane's contact frame: a still side has no velocity
/// and no inverse mass.
#[derive(Clone, Copy)]
struct Ends {
    va: WVec,
    wa: WVec,
    vb: WVec,
    wb: WVec,
    /// The velocities as read, so that only what the impulses changed is written back.
    read: [WVec; 4],
    dpa: WVec,
    dtha: WVec,
    dpb: WVec,
    dthb: WVec,
    ima: Wide,
    imb: Wide,
}

/// A row along axis `j` of the frame: its angular terms on each side and their responses.
#[derive(Clone, Copy)]
struct Row {
    j: usize,
    a: Arm,
    b: Arm,
    ia: WVec,
    ib: WVec,
}

impl Row {
    #[inline(always)]
    fn new(q: &Point, axes: (usize, usize, usize), inv_inertia: &[WSym; 2]) -> Self {
        let (a, b) = (Arm::new(&q.ra, axes), Arm::new(&q.rb, axes));
        Self { j: axes.0, a, b, ia: a.response(&inv_inertia[0]), ib: b.response(&inv_inertia[1]) }
    }
}

/// A packed body's state, if the index names one.
fn body(i: u32, state: &[BodyState]) -> Option<&BodyState> {
    if i == STILL { None } else { usize::try_from(i).ok().and_then(|i| state.get(i)) }
}

impl Ends {
    /// Reads each lane's bodies: their velocities, and their displacements when `positions`. Each side is read
    /// into lane arrays first and made a vector once: setting a vector's lanes one by one went through memory.
    #[inline(always)]
    fn load(c: &Bundle, frame: &Frame, state: &[BodyState], positions: bool) -> Self {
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
            let (dp, dth) =
                if positions { (frame.to(WVec::new(dp)), frame.to(WVec::new(dth))) } else { (WVec::ZERO, WVec::ZERO) };
            (frame.to(WVec::new(v)), frame.to(WVec::new(w)), dp, dth, Wide::new(im))
        };
        let (va, wa, dpa, dtha, ima) = side(&c.a, c.inv_mass[0]);
        let (vb, wb, dpb, dthb, imb) = side(&c.b, c.inv_mass[1]);
        Self { va, wa, vb, wb, read: [va, wa, vb, wb], dpa, dtha, dpb, dthb, ima, imb }
    }

    /// Adds what the impulses changed to each lane's bodies' velocities, in world axes: a lane no impulse moved
    /// keeps its bodies' velocities to the bit.
    #[inline(always)]
    fn store(&self, c: &Bundle, frame: &Frame, state: &[BodyState]) {
        let [va, wa, vb, wb] = self.read;
        let change = |now: WVec, was: WVec| frame.from(now - was).lanes();
        let sides =
            [(&c.a, change(self.va, va), change(self.wa, wa)), (&c.b, change(self.vb, vb), change(self.wb, wb))];
        for (ids, dv, dw) in sides {
            for ((&i, dv), dw) in ids.iter().zip(dv).zip(dw) {
                if let Some(s) = body(i, state) {
                    s.v.set(s.v.get() + dv);
                    s.w.set(s.w.get() + dw);
                }
            }
        }
    }

    /// A row's `J v`: the closing speed along `e_j`, `(v_b − v_a)_j + ω_b · (r_b × e_j) − ω_a · (r_a × e_j)`.
    #[inline(always)]
    fn row_velocity(&self, r: &Row) -> Wide {
        (part(&self.vb, r.j) - part(&self.va, r.j)) + r.b.dot(&self.wb) - r.a.dot(&self.wa)
    }

    /// An impulse `x` along a row, in the lanes `on`: each side's velocity changes by `±e_j x / m` and
    /// `±K (r × e_j) x`.
    #[inline(always)]
    fn push(&mut self, r: &Row, x: Wide, on: Mask) {
        let (va, vb) = (part(&self.va, r.j), part(&self.vb, r.j));
        *part_mut(&mut self.va, r.j) = Wide::select(on, va - x * self.ima, va);
        *part_mut(&mut self.vb, r.j) = Wide::select(on, vb + x * self.imb, vb);
        self.wa = WVec::select(on, self.wa - r.ia.scale(x), self.wa);
        self.wb = WVec::select(on, self.wb + r.ib.scale(x), self.wb);
    }
}

impl Bundle {
    /// Applies the kept impulses.
    pub(crate) fn warm_start(&self, state: &[BodyState]) {
        let frame = self.frame();
        let mut e = Ends::load(self, &frame, state, false);
        for (k, q) in self.points.iter().enumerate().take(self.used()) {
            let on = self.has(k);
            for (&lambda, axes) in q.lambda.iter().zip(AXES) {
                e.push(&Row::new(q, axes, &self.inv_inertia), lambda, on);
            }
        }
        e.store(self, &frame, state);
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
        let frame = self.frame();
        let mut e = Ends::load(self, &frame, state, !BIAS);
        let used = self.used();
        let has: [Mask; MAX_POINTS] = core::array::from_fn(|k| self.has(k));
        let Self { friction, inv_inertia, points, .. } = self;
        let (friction, inv_inertia) = (*friction, *inv_inertia);
        let fold = Wide::splat(if BIAS { 1.0 / h } else { 0.0 });
        for (q, &on) in points.iter_mut().zip(&has).take(used) {
            let live = on.and(q.mass[0].ne(Wide::ZERO));
            if !live.any() {
                continue;
            }
            let r = Row::new(q, AXES[0], &inv_inertia);
            let s = if BIAS { q.s0 } else { separation(q, &r, &e) };
            let (bias_v, mass_scale, impulse_scale) = speculative(s, h, BIAS, soft);
            let lambda = q.lambda[0];
            let d =
                -q.mass[0] * mass_scale * (e.row_velocity(&r) + q.drift[0] * fold + bias_v) - impulse_scale * lambda;
            let new = (lambda + d).max(Wide::ZERO);
            e.push(&r, new - lambda, live);
            q.lambda[0] = Wide::select(live, new, lambda);
        }
        for (q, &on) in points.iter_mut().zip(&has).take(used) {
            let limit = q.lambda[0] * friction;
            for axes in [AXES[1], AXES[2]] {
                let j = axes.0;
                let (Some(&mass), Some(&drift), Some(&lambda)) = (q.mass.get(j), q.drift.get(j), q.lambda.get(j))
                else {
                    continue;
                };
                let live = on.and(mass.ne(Wide::ZERO));
                if !live.any() {
                    continue;
                }
                let r = Row::new(q, axes, &inv_inertia);
                let vt = e.row_velocity(&r) + drift * fold;
                let new = (lambda - mass * vt).max(-limit).min(limit);
                e.push(&r, new - lambda, live);
                if let Some(l) = q.lambda.get_mut(j) {
                    *l = Wide::select(live, new, lambda);
                }
            }
        }
        e.store(self, &frame, state);
    }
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
/// is `θ · (r × n) + ½ ((θ · n)(θ · r) − |θ|² (r · n))`. Every vector is in the contact frame, where `n` is the
/// first axis.
#[inline(always)]
fn separation(q: &Point, normal: &Row, e: &Ends) -> Wide {
    let along = |dp: WVec, t: WVec, r: WVec, arm: &Arm| {
        dp.x + arm.dot(&t) + Wide::splat(0.5) * (t.x * t.dot(r) - t.dot(t) * r.x)
    };
    q.s0 + along(e.dpb, e.dthb, q.rb, &normal.b) - along(e.dpa, e.dtha, q.ra, &normal.a)
}
