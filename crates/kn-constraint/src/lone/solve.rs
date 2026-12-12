//! The packed solver's passes over a bundle of four constraints: warm start and soft projected Gauss-Seidel with
//! and without bias (Catto, "Solver2D", 2024). They are the general solver's contact rows (`solve.rs`) for
//! two lone bodies, written out and worked four constraints at once, each in its contact frame (`bundle.rs`): a
//! bundle reads its bodies once into each lane's frame, solves its points in order (each normal, then its two
//! friction directions), and adds what the impulses changed back in world axes. Lanes never mix, so each
//! constraint's result does not depend on its lane or its neighbours.
//!
//! A pass holds as little as it can in registers, as each row waits on the one before and a value spilled to
//! memory lengthens that wait: of the linear velocities only the closing one `v_b − v_a`, all a row reads, and
//! each side's change is found at the end from the impulses' change; the relaxing pass finds its separations
//! before its rows. With both velocities, the displacements and the masks held, a third of the pass's
//! instructions were loads and stores of spilled values.

mod coarse;
mod patch;

use coarse::Coarse;

use kn_math::DVec3;

use super::STILL;
use super::bundle::{AXES, Arm, Bundle, MAX_POINTS, Point};
use super::state::BodyState;
use super::wide::{Frame, LANES, Mask, WSym, WVec, Wide, part, part_mut};
use crate::solve::{MAX_PUSH, Soft};

/// What the rows read and change of each lane's two sides, in the lane's contact frame: the closing velocity
/// `v_b − v_a`, each side's angular velocity, and the sum of the inverse masses.
#[derive(Clone, Copy)]
struct Ends {
    u: WVec,
    wa: WVec,
    wb: WVec,
    ims: Wide,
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

/// Each lane's side's value of `get` (zero for a still side), as a vector in world axes.
#[inline(always)]
fn gather(ids: &[u32; LANES], state: &[BodyState], get: impl Fn(&BodyState) -> DVec3) -> WVec {
    let mut out = [DVec3::ZERO; LANES];
    for (o, &i) in out.iter_mut().zip(ids) {
        if let Some(s) = body(i, state) {
            *o = get(s);
        }
    }
    WVec::new(out)
}

impl Ends {
    /// Reads each lane's bodies' velocities into its frame. Each side is read into lane arrays first and made a
    /// vector once: setting a vector's lanes one by one went through memory.
    #[inline(always)]
    fn load(c: &Bundle, frame: &Frame, state: &[BodyState]) -> Self {
        let (va, vb) = (gather(&c.a, state, |s| s.v.get()), gather(&c.b, state, |s| s.v.get()));
        let (wa, wb) = (gather(&c.a, state, |s| s.w.get()), gather(&c.b, state, |s| s.w.get()));
        let ims = c.inv_mass[0] + c.inv_mass[1];
        Self { u: frame.to(vb - va), wa: frame.to(wa), wb: frame.to(wb), ims }
    }

    /// Adds what the pass changed to each lane's bodies' velocities, in world axes: the linear impulse `p` (the
    /// rows' impulses' change, along the frame's axes) over each side's mass, and the angular velocities' change
    /// since `was`. A lane no impulse moved keeps its bodies' velocities to the bit.
    #[inline(always)]
    fn store(&self, was: &Self, p: WVec, c: &Bundle, frame: &Frame, state: &[BodyState]) {
        let [ima, imb] = c.inv_mass;
        let dva = frame.from(p.scale(-ima)).lanes();
        let dvb = frame.from(p.scale(imb)).lanes();
        let dwa = frame.from(self.wa - was.wa).lanes();
        let dwb = frame.from(self.wb - was.wb).lanes();
        for (ids, dv, dw) in [(&c.a, dva, dwa), (&c.b, dvb, dwb)] {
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
        part(&self.u, r.j) + r.b.dot(&self.wb) - r.a.dot(&self.wa)
    }

    /// The constraint's velocity residual for a sweep that started from `was`: the most the sweep changed the
    /// relative velocity of any of its points along any of its rows. A sweep that changes none is at the fixed point
    /// of the constraint's projected Gauss-Seidel; the rows' own impulses may still move between points that share a
    /// load, as a patch's friction is spread, and that changes nothing the bodies do.
    #[inline(always)]
    fn moved<const N: usize>(
        &self,
        was: &Self,
        (normals, tangents): (&[Row; N], &patch::Rows<N>),
        has: &[Mask; N],
        used: usize,
    ) -> Wide {
        let (du, dwa, dwb) = (self.u - was.u, self.wa - was.wa, self.wb - was.wb);
        let along = |r: &Row| part(&du, r.j) + r.b.dot(&dwb) - r.a.dot(&dwa);
        let mut most = Wide::ZERO;
        for ((n, (t1, t2, _)), &on) in normals.iter().zip(tangents).zip(has).take(used) {
            for d in [along(n), along(t1), along(t2)] {
                most = most.max(Wide::select(on, d.max(-d), Wide::ZERO));
            }
        }
        most
    }

    /// `was` in the lanes of `mask`, this elsewhere.
    #[inline(always)]
    fn select(&self, mask: Mask, was: &Self) -> Self {
        let pick = |a: WVec, b: WVec| WVec {
            x: Wide::select(mask, b.x, a.x),
            y: Wide::select(mask, b.y, a.y),
            z: Wide::select(mask, b.z, a.z),
        };
        Self { u: pick(self.u, was.u), wa: pick(self.wa, was.wa), wb: pick(self.wb, was.wb), ims: self.ims }
    }

    /// An impulse `x` along a row (zero in the lanes it does not touch): the closing velocity changes by
    /// `e_j x (m_a⁻¹ + m_b⁻¹)` and each side's angular velocity by `±K (r × e_j) x`.
    #[inline(always)]
    fn push(&mut self, r: &Row, x: Wide) {
        let u = part_mut(&mut self.u, r.j);
        *u = *u + x * self.ims;
        self.wa = self.wa - r.ia.scale(x);
        self.wb = self.wb + r.ib.scale(x);
    }
}

/// A constraint has settled when a sweep changes no velocity along any of its rows by more than this, m/s (rad/s for
/// a twist): an update is the row's velocity error before it, projected onto what the row may push, so this is the
/// velocity residual of the constraint's own projected Gauss-Seidel (Erleben, "Velocity-based shock propagation for
/// multibody dynamics animation", *ACM TOG* 26(2), 2007, on PGS residuals). A tenth of a millimetre a second: a quarter
/// of the creep the slope test allows a resting box (1 mm in 2.5 s, `kn-physics` `a_box_on_a_gentle_incline_holds_still`)
/// and under a hundredth of the speed gravity gives a part in one 240 Hz step (41 mm/s), which each pass's first sweep
/// takes out. Ten microns a second held every test too, and cost scene H's pile 0.16 ms a step more in sweeps
/// (decisions §31). A test on the impulses' change against their size, as it was, stopped a narrow wheel's two tread
/// points 8 % apart at first contact, though they changed under a thousandth a sweep, and the wheel leaned and steered
/// off (#82; the round 14 review, finding 5).
const SETTLED: f64 = 1e-4;

/// The linear impulse a bundle's impulses moved from `was` to `now` amount to, along the frame's axes: their
/// change summed over the points.
#[inline(always)]
fn impulse<const N: usize>(now: &[Point; N], was: &[[Wide; 3]; N], used: usize) -> WVec {
    let mut p = [Wide::ZERO; 3];
    for (q, w) in now.iter().zip(was).take(used) {
        for ((p, &l), &w) in p.iter_mut().zip(&q.lambda).zip(w) {
            *p = *p + (l - w);
        }
    }
    let [x, y, z] = p;
    WVec { x, y, z }
}

impl Bundle {
    /// Applies the kept impulses.
    pub(crate) fn warm_start(&self, state: &[BodyState]) {
        let frame = self.frame();
        let start = Ends::load(self, &frame, state);
        let mut e = start;
        for (k, q) in self.points.iter().enumerate().take(self.used()) {
            let on = self.has(k);
            // Each axis written out, so that it is a constant and the vectors' parts stay in registers.
            let [n, t1, t2] = q.lambda;
            e.push(&Row::new(q, AXES[0], &self.inv_inertia), Wide::select(on, n, Wide::ZERO));
            e.push(&Row::new(q, AXES[1], &self.inv_inertia), Wide::select(on, t1, Wide::ZERO));
            e.push(&Row::new(q, AXES[2], &self.inv_inertia), Wide::select(on, t2, Wide::ZERO));
        }
        let p = impulse(&self.points, &[[Wide::ZERO; 3]; MAX_POINTS], self.used());
        e.store(&start, p, self, &frame, state);
    }

    /// One soft projected Gauss-Seidel pass over the points, with position correction (`bias`) or without: the
    /// normals first, then the friction with their impulses (Box2D v3's order). In the biased pass the bodies have
    /// not moved yet in this substep, so each separation is its start value, and every row is on the displacement
    /// the substep will make, `h J v + J ε` (the free motion's drift, which the exact integration adds to `h v`;
    /// [`Point::drift`]): the soft contact holds the positions the bodies will actually reach (Catto's soft step,
    /// "Solver2D", 2024, with the general solver's position projection, `project.rs`, folded into the row),
    /// and a sticking point stays put, where friction on `J v` alone let a box on a slope creep `½ g h² sin θ` a
    /// substep. The relaxing pass reads the separation the bodies reached.
    /// Returns how many of its constraints had not settled by the last sweep (see [`SETTLED`]).
    /// The relaxing pass gives a constraint at most `sweeps` (`Settings::contact_sweeps`).
    pub(crate) fn solve(&mut self, state: &[BodyState], (h, sweeps): (f64, usize), bias: bool, soft: Soft) -> u64 {
        // Compiled for four points and for the full room: a constraint of four or fewer (a box on a face, most of a
        // pile's) does the work of four.
        match (bias, self.used() <= 4) {
            (true, true) => self.pass::<true, 4>(state, h, 1, soft),
            (true, false) => self.pass::<true, MAX_POINTS>(state, h, 1, soft),
            (false, true) => self.pass::<false, 4>(state, h, sweeps, soft),
            (false, false) => self.pass::<false, MAX_POINTS>(state, h, sweeps, soft),
        }
    }

    /// [`Bundle::solve`], compiled with and without the bias, for constraints of up to `N` points.
    fn pass<const BIAS: bool, const N: usize>(
        &mut self,
        state: &[BodyState],
        h: f64,
        sweeps: usize,
        soft: Soft,
    ) -> u64 {
        let frame = self.frame();
        let used = self.used();
        let has: [Mask; N] = core::array::from_fn(|k| self.has(k));
        // Each of these per point for the points used alone: a constraint has room for eight, and most use four or
        // fewer (a box on a face), so whole-array copies doubled the pass's memory work when the room grew.
        let separations: [Wide; N] = if BIAS {
            let mut s = [Wide::ZERO; N];
            for (s, q) in s.iter_mut().zip(&self.points).take(used) {
                *s = q.s0;
            }
            s
        } else {
            self.separations(&frame, state, used)
        };
        let mut was = [[Wide::ZERO; 3]; N];
        for (w, q) in was.iter_mut().zip(&self.points).take(used) {
            *w = q.lambda;
        }
        let start = Ends::load(self, &frame, state);
        let mut e = start;
        let Self { friction, inv_inertia, points, .. } = self;
        let (friction, inv_inertia) = (*friction, *inv_inertia);
        let Some(points) = points.first_chunk_mut::<N>() else { return 0 };
        let fold = Wide::splat(if BIAS { 1.0 / h } else { 0.0 });
        // Each pass sweeps a constraint's own rows until its velocity residual settles (`SETTLED`, at most
        // `Settings::contact_sweeps`): a block Gauss-Seidel step, each constraint solved alone against its neighbours' last
        // impulses. One sweep of a face's corners left its rocking mode unconverged (a box held by friction on a slope
        // at 74 % of it rocked at 9.4 mrad/s and crept 2 mm/s until it slept, #79), and of a narrow wheel's two tread
        // points loaded the first of them more each step, which leaned it (#82).
        // The coarse space is for the soft (pushing) rows in the biased pass, the rigid ones in the relaxing pass.
        let (_, ms, is) = speculative(Wide::splat(-1.0), h, BIAS, soft);
        let unused = Row::new(&Point::default(), AXES[0], &inv_inertia);
        let normals: [Row; N] = core::array::from_fn(|i| match points.get(i) {
            Some(q) if i < used => Row::new(q, AXES[0], &inv_inertia),
            _ => unused,
        });
        // Every sweep of either pass starts with the coarse step on the patch's rigid modes (`coarse.rs`), monotone so
        // that it never raises the energy (#85; the round 15 review, finding 1). Left out of the relaxing pass, a
        // narrow wheel leaned past its test again and scene H's pile took 1.18 ms a step against 1.02 (decisions §32).
        // In the relaxing pass the coarse space holds the active rows alone, those pushing or closing, and is built
        // again when they change: a row at its bound (no push, its point parting) kept in it blocks the monotone step
        // at once, and the sweeps alone then moved the loads of a face's four points along their one dependent
        // direction 0.003 N s a sweep, for some 28 sweeps, until one reached zero (the truncated monotone correction:
        // Kornhuber, *Numer. Math.* 69, 1994, section 3).
        let mut active =
            if BIAS { has } else { active_rows(&e, (points, &normals), (&has, &separations), used, (h, soft)) };
        let mut coarse = Coarse::new((points, &normals), &active, used, (e.ims, ms, is));
        let tangents = patch::point_rows(&e, points, &inv_inertia, used);
        // Lanes whose constraint has settled (or has none): each keeps the sweep that settled it while its bundle's
        // other lanes go on, so no constraint's result depends on its lane or its neighbours.
        let present = has.first().copied().unwrap_or_default();
        let mut stopped = present.not();
        for _ in 0..sweeps.max(1) {
            let before = e;
            let mut kept = [[Wide::ZERO; 3]; N];
            for (k, q) in kept.iter_mut().zip(points.iter()).take(used) {
                *k = q.lambda;
            }
            if !BIAS {
                let now = active_rows(&e, (points, &normals), (&has, &separations), used, (h, soft));
                if now.iter().zip(&active).take(used).any(|(&a, &b)| a.and(b.not()).or(b.and(a.not())).any()) {
                    active = now;
                    coarse = Coarse::new((points, &normals), &active, used, (e.ims, ms, is));
                }
            }
            coarse.apply(&mut e, (points, &normals), (&active, &separations), used, (h, BIAS, fold, soft, is));
            if !BIAS {
                coarse.warp(&mut e, (points, &normals), &separations, used, (h, soft));
            }
            for (((q, &on), &s), r) in points.iter_mut().zip(&has).zip(&separations).zip(&normals).take(used) {
                let live = on.and(q.mass[0].ne(Wide::ZERO));
                if !live.any() {
                    continue;
                }
                let (bias_v, mass_scale, impulse_scale) = speculative(s, h, BIAS, soft);
                let lambda = q.lambda[0];
                let d =
                    -q.mass[0] * mass_scale * (e.row_velocity(r) + q.drift[0] * fold + bias_v) - impulse_scale * lambda;
                let new = Wide::select(live, (lambda + d).max(Wide::ZERO), lambda);
                e.push(r, new - lambda);
                q.lambda[0] = new;
            }
            patch::friction(&mut e, (points, &tangents), &has, used, friction, fold, &inv_inertia);
            if kn_body::profile::ENABLED {
                kn_body::profile::count(if BIAS { "packed: biased sweeps" } else { "packed: relaxing sweeps" }, 1);
            }
            if BIAS {
                break;
            }
            // The sweep's net change of the points' velocities, and each normal row's own projected residual: a
            // sweep's updates on two nearly dependent rows can cancel in the velocities while a point still closes
            // (+0.09999 and −0.09997 N s left one at 0.09996 m/s; the round 16 review, finding 6).
            let residual = e.moved(&before, (&normals, &tangents), &has, used).max(projected(
                &e,
                (points, &normals),
                (&has, &separations),
                used,
                (h, soft),
            ));
            e = e.select(stopped, &before);
            for (q, k) in points.iter_mut().zip(&kept).take(used) {
                for (now, &then) in q.lambda.iter_mut().zip(k) {
                    *now = Wide::select(stopped, then, *now);
                }
            }
            stopped = stopped.or(residual.gt(Wide::splat(SETTLED)).not());
            if !stopped.not().and(present).any() {
                break;
            }
        }
        let open = if BIAS { Mask::default() } else { stopped.not().and(present) };
        e.store(&start, impulse(points, &was, used), self, &frame, state);
        open.count()
    }

    /// Each point's separation now: its start value plus how far the anchors have moved along the normal. An
    /// anchor at offset `r` turned by `θ` moves by `θ × r + ½ θ × (θ × r)` (the rotation's series to second order;
    /// its error is `|θ|³ |r| / 6`, 0.3 % of `r` at a quarter radian, the most a body turns in a substep), whose
    /// part along `n` is `θ · (r × n) + ½ ((θ · n)(θ · r) − |θ|² (r · n))`. The turns are in the contact frame,
    /// where `n` is the first axis.
    #[inline(always)]
    fn separations<const N: usize>(&self, frame: &Frame, state: &[BodyState], used: usize) -> [Wide; N] {
        let moved = |ids: &[u32; LANES]| (gather(ids, state, |s| s.dp.get()), gather(ids, state, |s| s.dth.get()));
        let ((dpa, tha), (dpb, thb)) = (moved(&self.a), moved(&self.b));
        let (dp, tha, thb) = (frame.n.dot(dpb - dpa), frame.to(tha), frame.to(thb));
        let turn = |t: WVec, r: WVec, arm: Arm| arm.dot(&t) + Wide::splat(0.5) * (t.x * t.dot(r) - t.dot(t) * r.x);
        let mut out = [Wide::ZERO; N];
        for (s, q) in out.iter_mut().zip(&self.points).take(used) {
            // A round side turns about its centre of curvature, `r ∓ ρ n` (`Point::round`; `n` the frame's first axis).
            let centre = |r: WVec, shift: Wide| WVec { x: Wide::select(shift.ne(Wide::ZERO), r.x + shift, r.x), ..r };
            let (ca, cb) = (centre(q.ra, -q.round[0]), centre(q.rb, q.round[1]));
            let (a, b) = (Arm::new(&ca, AXES[0]), Arm::new(&cb, AXES[0]));
            *s = q.s0 + dp + turn(thb, cb, b) - turn(tha, ca, a);
        }
        out
    }
}

/// The relaxing pass's active normal rows: each present row pushing (`λ > 0`) or closing past its gap's speed.
#[inline(always)]
fn active_rows<const N: usize>(
    e: &Ends,
    (points, normals): (&[Point; N], &[Row; N]),
    (has, separations): (&[Mask; N], &[Wide; N]),
    used: usize,
    (h, soft): (f64, Soft),
) -> [Mask; N] {
    let mut out = [Mask::default(); N];
    for ((((slot, q), &on), &s), r) in out.iter_mut().zip(points).zip(has).zip(separations).zip(normals).take(used) {
        let (bias_v, _, _) = speculative(s, h, false, soft);
        let closing = Wide::ZERO.gt(e.row_velocity(r) + bias_v);
        let [load, ..] = q.lambda;
        *slot = on.and(load.gt(Wide::ZERO).or(closing));
    }
    out
}

/// The most any live normal row of the relaxing pass is off its complementarity condition, as a speed: `|λ − max(0, λ +
/// d)| / m`, where `d` is the update a projected Gauss-Seidel step would make on the row now (Cottle, Pang and Stone,
/// *The Linear Complementarity Problem*, 1992, section 5.2: the natural residual). A row pushing on a closing point, or
/// holding an impulse while its point parts, reads its own error.
#[inline(always)]
fn projected<const N: usize>(
    e: &Ends,
    (points, normals): (&[Point; N], &[Row; N]),
    (has, separations): (&[Mask; N], &[Wide; N]),
    used: usize,
    (h, soft): (f64, Soft),
) -> Wide {
    let mut most = Wide::ZERO;
    for (((q, &on), &s), r) in points.iter().zip(has).zip(separations).zip(normals).take(used) {
        let ([mass, ..], [lambda, ..]) = (q.mass, q.lambda);
        let live = on.and(mass.ne(Wide::ZERO));
        let (bias_v, mass_scale, impulse_scale) = speculative(s, h, false, soft);
        let d = -mass * mass_scale * (e.row_velocity(r) + bias_v) - impulse_scale * lambda;
        let off = lambda - (lambda + d).max(Wide::ZERO);
        let speed = off.max(-off).over(Wide::select(live, mass, Wide::splat(1.0)));
        most = most.max(Wide::select(live, speed, Wide::ZERO));
    }
    most
}

/// A speculative contact's target speed and softness, lane by lane, as `solve::speculative` gives them: a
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

#[cfg(test)]
mod tests;
