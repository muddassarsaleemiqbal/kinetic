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

mod patch;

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

/// How little a sweep may move a constraint's impulses, against their size, for the relaxing pass to stop sweeping it:
/// a part in a thousand.
const SETTLED: f64 = 1e-3;
/// The most sweeps the relaxing pass gives one constraint.
const MAX_SWEEPS: usize = 8;

/// Whether no lane's impulses moved more than [`SETTLED`] of their size since `before`.
#[inline(always)]
fn settled(now: &[Point; MAX_POINTS], before: &[[Wide; 3]; MAX_POINTS], used: usize) -> bool {
    let (mut moved, mut size) = (Wide::ZERO, Wide::ZERO);
    for (q, b) in now.iter().zip(before).take(used) {
        for (&l, &w) in q.lambda.iter().zip(b) {
            let d = l - w;
            moved = moved + d * d;
            size = size + l * l;
        }
    }
    !moved.gt(size * Wide::splat(SETTLED * SETTLED)).any()
}

/// The linear impulse a bundle's impulses moved from `was` to `now` amount to, along the frame's axes: their
/// change summed over the points.
#[inline(always)]
fn impulse(now: &[Point; MAX_POINTS], was: &[[Wide; 3]; MAX_POINTS], used: usize) -> WVec {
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
    pub(crate) fn solve(&mut self, state: &[BodyState], h: f64, bias: bool, soft: Soft) {
        if bias { self.pass::<true>(state, h, soft) } else { self.pass::<false>(state, h, soft) }
    }

    /// [`Bundle::solve`], compiled once with and once without the bias.
    fn pass<const BIAS: bool>(&mut self, state: &[BodyState], h: f64, soft: Soft) {
        let frame = self.frame();
        let used = self.used();
        let has: [Mask; MAX_POINTS] = core::array::from_fn(|k| self.has(k));
        let separations = if BIAS { self.points.map(|q| q.s0) } else { self.separations(&frame, state, used) };
        let was = self.points.map(|q| q.lambda);
        let start = Ends::load(self, &frame, state);
        let mut e = start;
        let Self { friction, inv_inertia, points, .. } = self;
        let (friction, inv_inertia) = (*friction, *inv_inertia);
        let fold = Wide::splat(if BIAS { 1.0 / h } else { 0.0 });
        // The relaxing pass leaves the velocity the step ends with, and one sweep of a face's corners leaves its rocking
        // mode unconverged: a box held by friction on a slope at 74 % of it rocked at 9.4 mrad/s, which the next
        // biased pass (on positions) does not remove, and crept 2 mm/s until it slept. So the relaxing pass sweeps a
        // constraint's own rows again until its impulses move less than `SETTLED` of themselves (at most
        // `MAX_SWEEPS`): a block Gauss-Seidel step, each constraint solved alone against its neighbours' last
        // impulses (#79). The biased pass is a soft step on positions and is swept once.
        let sweeps = if BIAS { 1 } else { MAX_SWEEPS };
        for sweep in 0..sweeps {
            let before = points.map(|q| q.lambda);
            for ((q, &on), &s) in points.iter_mut().zip(&has).zip(&separations).take(used) {
                let live = on.and(q.mass[0].ne(Wide::ZERO));
                if !live.any() {
                    continue;
                }
                let r = Row::new(q, AXES[0], &inv_inertia);
                let (bias_v, mass_scale, impulse_scale) = speculative(s, h, BIAS, soft);
                let lambda = q.lambda[0];
                let d = -q.mass[0] * mass_scale * (e.row_velocity(&r) + q.drift[0] * fold + bias_v)
                    - impulse_scale * lambda;
                let new = Wide::select(live, (lambda + d).max(Wide::ZERO), lambda);
                e.push(&r, new - lambda);
                q.lambda[0] = new;
            }
            patch::friction(&mut e, points, &has, used, friction, fold, &inv_inertia);
            if sweep + 1 < sweeps && settled(points, &before, used) {
                break;
            }
        }
        e.store(&start, impulse(points, &was, used), self, &frame, state);
    }

    /// Each point's separation now: its start value plus how far the anchors have moved along the normal. An
    /// anchor at offset `r` turned by `θ` moves by `θ × r + ½ θ × (θ × r)` (the rotation's series to second order;
    /// its error is `|θ|³ |r| / 6`, 0.3 % of `r` at a quarter radian, the most a body turns in a substep), whose
    /// part along `n` is `θ · (r × n) + ½ ((θ · n)(θ · r) − |θ|² (r · n))`. The turns are in the contact frame,
    /// where `n` is the first axis.
    #[inline(always)]
    fn separations(&self, frame: &Frame, state: &[BodyState], used: usize) -> [Wide; MAX_POINTS] {
        let moved = |ids: &[u32; LANES]| (gather(ids, state, |s| s.dp.get()), gather(ids, state, |s| s.dth.get()));
        let ((dpa, tha), (dpb, thb)) = (moved(&self.a), moved(&self.b));
        let (dp, tha, thb) = (frame.n.dot(dpb - dpa), frame.to(tha), frame.to(thb));
        let turn = |t: WVec, r: WVec, arm: Arm| arm.dot(&t) + Wide::splat(0.5) * (t.x * t.dot(r) - t.dot(t) * r.x);
        let mut out = [Wide::ZERO; MAX_POINTS];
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
