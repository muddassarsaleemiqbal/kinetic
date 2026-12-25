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
mod coupled;
mod patch;
mod schur;
mod ssn;

use coarse::{Coarse, Yield};
use coupled::Asked;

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
        let [ka, kb] = inv_inertia;
        Self { j: axes.0, a, b, ia: a.response(ka), ib: b.response(kb) }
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
        let [ima, imb] = c.inv_mass;
        let ims = ima + imb;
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

    /// The closing velocity at a point's anchors, along the frame's axes.
    #[inline(always)]
    fn at(&self, q: &Point) -> WVec {
        let cross =
            |w: WVec, r: WVec| WVec { x: w.y * r.z - w.z * r.y, y: w.z * r.x - w.x * r.z, z: w.x * r.y - w.y * r.x };
        self.u + cross(self.wb, q.rb) - cross(self.wa, q.ra)
    }

    /// A row's `J v`: the closing speed along `e_j`, `(v_b − v_a)_j + ω_b · (r_b × e_j) − ω_a · (r_a × e_j)`.
    #[inline(always)]
    fn row_velocity(&self, r: &Row) -> Wide {
        part(&self.u, r.j) + r.b.dot(&self.wb) - r.a.dot(&self.wa)
    }

    /// The constraint's velocity residual for a sweep that started from `was`: the most the sweep changed the
    /// relative velocity of any of its points along any of its three frame axes. Computed directly from the point
    /// anchors (`du + dwb × r_b − dwa × r_a`) without requiring per-point tangent rows.
    #[inline(always)]
    fn moved<const N: usize>(&self, was: &Self, points: &[Point; N], has: &[Mask; N], used: usize) -> Wide {
        let (du, dwa, dwb) = (self.u - was.u, self.wa - was.wa, self.wb - was.wb);
        let cross =
            |w: WVec, r: WVec| WVec { x: w.y * r.z - w.z * r.y, y: w.z * r.x - w.x * r.z, z: w.x * r.y - w.y * r.x };
        let mut most = Wide::ZERO;
        for (q, &on) in points.iter().zip(has).take(used) {
            let dv = du + cross(dwb, q.rb) - cross(dwa, q.ra);
            for d in [dv.x, dv.y, dv.z] {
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
/// multibody dynamics animation", *ACM TOG* 26(2), 2007, on PGS residuals). A nanometre a second, in both passes: a
/// sliding point's friction leans off its slip by about what the sweeps leave of its velocity over the slip speed,
/// and a face's points' leans cancel only as they settle. At a tenth of a millimetre a second (decisions §31), with one
/// sweep in the biased pass, a welded pair of cubes sliding at 3 m/s turned and its weld read a sideways 4e-6 N, four
/// times what it read at 12 m/s (#90). A test on the impulses' change against their size, as it once was, stopped a
/// narrow wheel's two tread points 8 % apart at first contact, though they changed under a thousandth a sweep, and the
/// wheel leaned and steered off (#82; the round 14 review, finding 5).
const SETTLED: f64 = 1e-9;

/// The sweep of the biased pass that tries the coupled step again, for the points that push then: a patch on an edge or on
/// three corners stuck no less, and the first try, with every point in it, had to refuse it (decisions §1511).
const RETRY: usize = 1;
/// The sweep of the biased pass and that of the relaxing one before which Newton takes the lanes that still move, those that
/// slide or lift: the sweeps come to the same answer, some at 0.95 a sweep (decisions §1511).
const NEWTON: [usize; 2] = [4, 8];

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
        // Each axis written out, so that it is a constant and the vectors' parts stay in registers.
        let [along_n, along_t1, along_t2] = AXES;
        for (k, q) in self.points.iter().enumerate().take(self.used()) {
            let on = self.has(k);
            let [n, t1, t2] = q.lambda;
            e.push(&Row::new(q, along_n, &self.inv_inertia), Wide::select(on, n, Wide::ZERO));
            e.push(&Row::new(q, along_t1, &self.inv_inertia), Wide::select(on, t1, Wide::ZERO));
            e.push(&Row::new(q, along_t2, &self.inv_inertia), Wide::select(on, t2, Wide::ZERO));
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
    /// Either pass gives a constraint at most `sweeps` (`Settings::contact_sweeps`).
    pub(crate) fn solve(&mut self, state: &[BodyState], (h, sweeps): (f64, usize), bias: bool, soft: Soft) -> u64 {
        // Compiled for four points and for the full room: a constraint of four or fewer (a box on a face, most of a
        // pile's) does the work of four.
        match (bias, self.used() <= 4) {
            (true, true) => self.pass::<true, 4>(state, h, sweeps, soft),
            (true, false) => self.pass::<true, MAX_POINTS>(state, h, sweeps, soft),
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
        let [along_n, ..] = AXES;
        let unused = Row::new(&Point::default(), along_n, &inv_inertia);
        let normals: [Row; N] = core::array::from_fn(|i| match points.get(i) {
            Some(q) if i < used => Row::new(q, along_n, &inv_inertia),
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
        let yields = Yield::new(e.ims, &inv_inertia);
        let (open, swept) = run_sweeps::<BIAS, N>(
            &mut e,
            points,
            &normals,
            (&has, &separations),
            yields,
            used,
            sweeps,
            (friction, fold, &inv_inertia),
            (h, soft, ms, is),
        );
        e.store(&start, impulse(points, &was, used), self, &frame, state);
        if !BIAS {
            self.sweeps = swept;
        }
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
        let [along_n, ..] = AXES;
        for (s, q) in out.iter_mut().zip(&self.points).take(used) {
            // Each side turns about its anchor, its share of the anchors' gap from the arms' shared point
            // (`Point::share`, `Point::gap`), or a round side about its centre of curvature, `r ∓ ρ n` from it
            // (`Point::round`; `n` the frame's first axis).
            let [round_a, round_b] = q.round;
            let (w, v) = (q.share, Wide::splat(1.0) - q.share);
            let [gy, gz] = q.gap;
            let ca = WVec { x: q.ra.x - q.s0 * w - round_a, y: q.ra.y - gy * w, z: q.ra.z - gz * w };
            let cb = WVec { x: q.rb.x + q.s0 * v + round_b, y: q.rb.y + gy * v, z: q.rb.z + gz * v };
            let (a, b) = (Arm::new(&ca, along_n), Arm::new(&cb, along_n));
            *s = q.s0 + dp + turn(thb, cb, b) - turn(tha, ca, a);
        }
        out
    }
}

#[inline(always)]
#[expect(clippy::too_many_arguments, reason = "SIMD inner sweep loop over split bundle state")]
fn run_sweeps<const BIAS: bool, const N: usize>(
    e: &mut Ends,
    points: &mut [Point; N],
    normals: &[Row; N],
    (has, separations): (&[Mask; N], &[Wide; N]),
    yields: Yield,
    used: usize,
    sweeps: usize,
    (friction, fold, inv_inertia): (Wide, Wide, &[WSym; 2]),
    (h, soft, ms, is): (f64, Soft, Wide, Wide),
) -> (Mask, [u8; LANES]) {
    let mut active = if BIAS { *has } else { settled(e, (points, normals), (has, separations), used, (h, soft)).1 };
    let mut next = active;
    let mut coarse = Coarse::new::<BIAS>((points, normals), &active, used, (yields, ms, is));
    let mut tangents: Option<patch::Rows<N>> = None;
    let present = has.first().copied().unwrap_or_default();
    let mut stopped = present.not();
    let (mut try1, mut try2) = (present, present);
    // How many sweeps each lane is still moving in: the layout groups lanes that take alike into a bundle.
    let mut swept = [0_u8; LANES];
    for iter in 0..sweeps.max(1) {
        let live = stopped.not().and(present);
        for (i, n) in swept.iter_mut().enumerate() {
            if live.lane(i) {
                *n = n.saturating_add(1);
            }
        }
        let (mut prev_stopped, mut before, mut kept) = (stopped, *e, snapshot_lambda(points, used));
        if !BIAS {
            let changed = changed_lanes(&next, &active, used);
            if changed.any() {
                active = next;
                coarse = Coarse::new::<false>((points, normals), &active, used, (yields, ms, is));
                (try1, try2) = (try1.or(changed), try2.or(changed));
            }
        }
        let [push, relax] = NEWTON;
        if iter == if BIAS { push } else { relax } {
            let todo = stopped.not().and(present);
            let targets = ssn::Targets::new::<BIAS>(points, separations, used, (h, fold, soft));
            let ssn_solved = ssn::try_step(e, points, (has, &targets), used, (friction, inv_inertia), todo);
            if ssn_solved.any() {
                stopped = stopped.or(ssn_solved);
                if !stopped.not().and(present).any() {
                    count_sweep(false);
                    break;
                }
                (prev_stopped, before, kept) = (stopped, *e, snapshot_lambda(points, used));
            }
        }
        let (skip_split, partial, c_act) = if BIAS {
            let asked = Asked { h, soft, fold, ms, is };
            let (rows, sides) = ((has, separations), (friction, inv_inertia));
            let todo = stopped.not().and(present);
            let exact = match iter {
                0 => coupled_push(e, points, normals, rows, has, used, sides, &coarse, todo, asked),
                RETRY => push_again(e, points, normals, rows, used, sides, yields, todo, asked),
                _ => Mask::default(),
            };
            stopped = stopped.or(exact);
            (exact, Mask::default(), active)
        } else {
            let tries = (&mut stopped, &mut try1, &mut try2);
            let rows = (has, &active, separations);
            try_coupled_step(e, points, normals, rows, used, (friction, inv_inertia), &coarse, tries, (h, soft))
        };
        if !stopped.not().and(present).any() {
            count_sweep(false);
            break;
        }
        if !BIAS && !stopped.not().and(skip_split.not()).and(present).any() {
            count_sweep(false);
            next = c_act;
            restore_lanes(e, points, prev_stopped, &before, &kept, used);
            continue;
        }
        if stopped.not().and(skip_split.not()).and(present).any() {
            split_sweep::<BIAS, N>(
                e,
                points,
                (normals, &mut tangents),
                (has, &active, separations),
                used,
                (friction, fold, inv_inertia),
                &coarse,
                skip_split,
                (h, soft, is),
            );
        }
        count_sweep(BIAS);
        let residual = if BIAS {
            e.moved(&before, points, has, used)
        } else {
            let (rows_off, now) = settled(e, (points, normals), (has, separations), used, (h, soft));
            next = now;
            e.moved(&before, points, has, used).max(rows_off)
        };
        restore_lanes(e, points, prev_stopped, &before, &kept, used);
        stopped = stopped.or(residual.gt(Wide::splat(SETTLED)).not().and(partial.not()));
        if !stopped.not().and(present).any() {
            break;
        }
    }
    (if BIAS { Mask::default() } else { stopped.not().and(present) }, swept)
}

/// Counts a sweep of either pass, when profiling.
#[inline(always)]
fn count_sweep(bias: bool) {
    if kn_body::profile::ENABLED {
        kn_body::profile::count(if bias { "packed: biased sweeps" } else { "packed: relaxing sweeps" }, 1);
    }
}

#[inline(always)]
#[expect(clippy::too_many_arguments, reason = "SIMD inner coupled step over split bundle state")]
fn try_coupled_step<const N: usize>(
    e: &mut Ends,
    points: &mut [Point; N],
    normals: &[Row; N],
    (has, active, separations): (&[Mask; N], &[Mask; N], &[Wide; N]),
    used: usize,
    (friction, inv_inertia): (Wide, &[WSym; 2]),
    coarse: &Coarse<N>,
    (stopped, try1, try2): (&mut Mask, &mut Mask, &mut Mask),
    (h, soft): (f64, Soft),
) -> (Mask, Mask, [Mask; N]) {
    let todo = stopped.not().and(try1.or(*try2));
    if !todo.any() {
        return (Mask::default(), Mask::default(), *active);
    }
    let (one, zero) = (Wide::splat(1.0), Wide::ZERO);
    let (took, full) = coupled::try_step::<false, N>(
        e,
        points,
        normals,
        has,
        active,
        separations,
        used,
        friction,
        inv_inertia,
        coarse,
        todo,
        Asked { h, soft, fold: zero, ms: one, is: zero },
    );
    // Spend one coupled retry token per lane (2 tries per active set, strictly lane-independent).
    let spent_second = todo.and(try1.not());
    *try2 = try2.and(spent_second.not());
    *try1 = try1.and(todo.not());
    if !took.any() {
        return (Mask::default(), Mask::default(), *active);
    }
    let (c_off, c_act) = settled(e, (points, normals), (has, separations), used, (h, soft));
    let t_off = tangent_residual(e, points, active, used);
    let exact = full.and(c_off.max(t_off).gt(Wide::splat(SETTLED)).not());
    *stopped = stopped.or(exact);
    let partial = took.and(full.not());
    let warped = full.and(exact.not());
    *try1 = try1.and(warped.not());
    *try2 = try2.and(warped.not());
    (exact.or(partial), partial, c_act)
}

/// The biased pass's coupled step again ([`RETRY`]), on the lanes `todo` and for the points that push now. Which lanes it
/// settled. Out of line: most bundles settle before it, and the pass's own code is the faster for being short.
#[inline(never)]
#[expect(clippy::too_many_arguments, reason = "SIMD inner coupled step over split bundle state")]
fn push_again<const N: usize>(
    e: &mut Ends,
    points: &mut [Point; N],
    normals: &[Row; N],
    (has, separations): (&[Mask; N], &[Wide; N]),
    used: usize,
    sides: (Wide, &[WSym; 2]),
    yields: Yield,
    todo: Mask,
    asked: Asked,
) -> Mask {
    let pushing = pushing(points, has, used);
    let coarse = Coarse::new::<true>((points, normals), &pushing, used, (yields, asked.ms, asked.is));
    coupled_push(e, points, normals, (has, separations), &pushing, used, sides, &coarse, todo, asked)
}

/// Those of the points that push, lane by lane.
#[inline(always)]
fn pushing<const N: usize>(points: &[Point; N], has: &[Mask; N], used: usize) -> [Mask; N] {
    let mut out = [Mask::default(); N];
    for ((slot, q), &on) in out.iter_mut().zip(points).zip(has).take(used) {
        let [load, ..] = q.lambda;
        *slot = on.and(load.gt(Wide::ZERO));
    }
    out
}

/// The biased pass's coupled step ([`coupled::try_step`]) of the points `active` on the lanes `present`, and which of them
/// it settled: no row, and no force or twist of the friction as a whole, would change a speed by more than [`SETTLED`] now. The rows' softness, a
/// gap's row rigid beside the others, and the drift are in the step, so where the patch sticks and every point pushes it is
/// the pass's own fixed point, found at once; the sweeps came to it at `ρ ≈ 0.6` a sweep, three of them on average in a
/// pile of boxes, or at 0.9 where four corners' loads had to shift among them (`coupled.rs`, `Shift`).
#[inline(always)]
#[expect(clippy::too_many_arguments, reason = "SIMD inner coupled step over split bundle state")]
fn coupled_push<const N: usize>(
    e: &mut Ends,
    points: &mut [Point; N],
    normals: &[Row; N],
    (has, separations): (&[Mask; N], &[Wide; N]),
    active: &[Mask; N],
    used: usize,
    (friction, inv_inertia): (Wide, &[WSym; 2]),
    coarse: &Coarse<N>,
    present: Mask,
    asked: Asked,
) -> Mask {
    if !present.any() {
        return Mask::default();
    }
    let (took, _) = coupled::try_step::<true, N>(
        e,
        points,
        normals,
        has,
        active,
        separations,
        used,
        friction,
        inv_inertia,
        coarse,
        present,
        asked,
    );
    if !took.any() {
        return Mask::default();
    }
    let Asked { h, soft, fold, .. } = asked;
    let zero = Wide::ZERO;
    let mut most = zero;
    for (((q, &on), &s), r) in points.iter().zip(has).zip(separations).zip(normals).take(used) {
        let (mass, [lambda, ..], [drift, ..]) = (q.mass, q.lambda, q.drift);
        let live = on.and(mass.ne(zero));
        let (bias_v, mass_scale, impulse_scale) = speculative(s, h, true, soft);
        let d = -mass * mass_scale * (e.row_velocity(r) + drift * fold + bias_v) - impulse_scale * lambda;
        let off = lambda - (lambda + d).max(zero);
        let speed = off.max(-off).over(Wide::select(live, mass, Wide::splat(1.0)));
        most = most.max(Wide::select(live, speed, zero));
    }
    let p = patch::Patch::new(points, has, used);
    let slip = patch::fit(points, has, &p, used, |q| {
        let v = e.at(q);
        let [_, drift1, drift2] = q.drift;
        (v.y + drift1 * fold, v.z + drift2 * fold)
    });
    let [g1, g2, turn] = slip;
    let limit = Wide::splat(SETTLED * SETTLED);
    let still = (g1 * g1 + g2 * g2).gt(limit).not().and((turn * turn * p.spread).gt(limit * p.load).not());
    took.and(most.gt(Wide::splat(SETTLED)).not()).and(still)
}

#[inline(always)]
fn tangent_residual<const N: usize>(e: &Ends, points: &[Point; N], active: &[Mask; N], used: usize) -> Wide {
    let mut most = Wide::ZERO;
    for (q, &on) in points.iter().zip(active).take(used) {
        let v = e.at(q);
        for d in [v.y, v.z] {
            most = most.max(Wide::select(on, d.max(-d), Wide::ZERO));
        }
    }
    most
}

#[inline(always)]
fn snapshot_lambda<const N: usize>(points: &[Point; N], used: usize) -> [[Wide; 3]; N] {
    let mut out = [[Wide::ZERO; 3]; N];
    for (dst, q) in out.iter_mut().zip(points.iter()).take(used) {
        *dst = q.lambda;
    }
    out
}

#[inline(always)]
fn restore_lanes<const N: usize>(
    e: &mut Ends,
    points: &mut [Point; N],
    mask: Mask,
    was_e: &Ends,
    was_lam: &[[Wide; 3]; N],
    used: usize,
) {
    *e = e.select(mask, was_e);
    for (q, k) in points.iter_mut().zip(was_lam).take(used) {
        for (now, &then) in q.lambda.iter_mut().zip(k) {
            *now = Wide::select(mask, then, *now);
        }
    }
}

#[inline(always)]
fn changed_lanes<const N: usize>(a: &[Mask; N], b: &[Mask; N], used: usize) -> Mask {
    let mut diff = Mask::default();
    for (&x, &y) in a.iter().zip(b).take(used) {
        diff = diff.or(x.and(y.not())).or(y.and(x.not()));
    }
    diff
}

#[inline(always)]
#[expect(clippy::too_many_arguments, reason = "SIMD inner sweep over split bundle state")]
fn split_sweep<const BIAS: bool, const N: usize>(
    e: &mut Ends,
    points: &mut [Point; N],
    (normals, tangents): (&[Row; N], &mut Option<patch::Rows<N>>),
    (has, active, separations): (&[Mask; N], &[Mask; N], &[Wide; N]),
    used: usize,
    (friction, fold, inv_inertia): (Wide, Wide, &[WSym; 2]),
    coarse: &Coarse<N>,
    keep_mask: Mask,
    (h, soft, is): (f64, Soft, Wide),
) {
    let save_e = *e;
    let save_lam = if keep_mask.any() { snapshot_lambda(points, used) } else { [[Wide::ZERO; 3]; N] };
    coarse.apply(e, (points, normals), (active, separations), used, (h, BIAS, fold, soft, is));
    if !BIAS {
        coarse.warp(e, (points, normals), separations, used, (h, soft));
    }
    for (((q, &on), &s), r) in points.iter_mut().zip(has).zip(separations).zip(normals).take(used) {
        let live = on.and(q.mass.ne(Wide::ZERO));
        if !live.any() {
            continue;
        }
        let (bias_v, mass_scale, impulse_scale) = speculative(s, h, BIAS, soft);
        let ([lambda_n, ..], [drift_n, ..]) = (&mut q.lambda, q.drift);
        let lambda = *lambda_n;
        let d = -q.mass * mass_scale * (e.row_velocity(r) + drift_n * fold + bias_v) - impulse_scale * lambda;
        let new = Wide::select(live, (lambda + d).max(Wide::ZERO), lambda);
        e.push(r, new - lambda);
        *lambda_n = new;
    }
    patch::friction(e, (points, tangents), has, used, friction, fold, inv_inertia);
    if keep_mask.any() {
        restore_lanes(e, points, keep_mask, &save_e, &save_lam, used);
    }
}

/// The relaxing pass's normal rows as they stand: the most any live one is off its complementarity condition, as a
/// speed, `|λ − max(0, λ + d)| / m`, where `d` is the update a projected Gauss-Seidel step would make on it now (Cottle,
/// Pang and Stone, *The Linear Complementarity Problem*, 1992, section 5.2: the natural residual), and which are
/// active, pushing (`λ > 0`) or closing past their gap's speed. A row pushing on a closing point, or holding an
/// impulse while its point parts, reads its own error.
#[inline(always)]
fn settled<const N: usize>(
    e: &Ends,
    (points, normals): (&[Point; N], &[Row; N]),
    (has, separations): (&[Mask; N], &[Wide; N]),
    used: usize,
    (h, soft): (f64, Soft),
) -> (Wide, [Mask; N]) {
    let mut most = Wide::ZERO;
    let mut active = [Mask::default(); N];
    for ((((slot, q), &on), &s), r) in active.iter_mut().zip(points).zip(has).zip(separations).zip(normals).take(used) {
        let (mass, [lambda, ..]) = (q.mass, q.lambda);
        let live = on.and(mass.ne(Wide::ZERO));
        let (bias_v, mass_scale, impulse_scale) = speculative(s, h, false, soft);
        let v = e.row_velocity(r) + bias_v;
        let d = -mass * mass_scale * v - impulse_scale * lambda;
        let off = lambda - (lambda + d).max(Wide::ZERO);
        let speed = off.max(-off).over(Wide::select(live, mass, Wide::splat(1.0)));
        most = most.max(Wide::select(live, speed, Wide::ZERO));
        *slot = on.and(lambda.gt(Wide::ZERO).or(Wide::ZERO.gt(v)));
    }
    (most, active)
}

/// A speculative contact's target speed and softness, lane by lane, as `solve::speculative` gives them: a
/// gap is closed at most to touching within the substep (rigid), an overlap is pushed out softly in the biased pass
/// (at most [`MAX_PUSH`]) and not at all in the relaxing one.
#[inline(always)]
fn speculative(c: Wide, h: f64, bias: bool, soft: Soft) -> (Wide, Wide, Wide) {
    let open = c.gt(Wide::splat(1e-12));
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
