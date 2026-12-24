//! A constraint's friction: each point on its own Coulomb disk, `|t_i| ≤ μ λ_n,i`, found by one exact solve of the
//! whole patch where it sticks (#79; the round 14 review, finding 2).
//!
//! Point by point alone, one sweep cannot move the friction from one point to another: a box on a slope at 74 % of its
//! friction crept 2 mm/s until it slept, its uphill corner at its own limit and its last corner using a ninth of its
//! own. So the patch is solved first as one: the force at its centre of pressure and the twist about the normal that
//! stop it, `K⁻¹ v` of the 3 × 3 block of those three rows (cross terms included), spread on the points in proportion
//! to their normal loads, `t_i = λ_n,i (F / Σλ_n + τ (n × d_i) / Σ λ_n,j |d_j|²)`, `d_i` each point's offset from
//! the centre of pressure; that spread reads back exactly as `F` and `τ` (the centre being the loads' mean), and is the
//! least `Σ |t_i|² / λ_n,i` that does. That correction is added to each point's old impulse (a correction on the
//! spread's three columns, which leaves the rest of the old impulses as they were), and taken when every point stays
//! within its own disk, `|t_i| ≤ μ λ_n,i`: the patch then sticks, each point within Coulomb's law.
//!
//! Where it is not, the patch slides, and each point is solved on its own disk against the others' last impulses, its
//! two rows' 2 × 2 block exact (`disk_block`). The relaxing and biased passes sweep a constraint until its velocity
//! residual settles (`solve.rs`), so it ends at a point-wise Coulomb answer. An earlier patch clamped its force to `μ
//! Σλ_n` and its twist to `μ Σ λ_n,i d_i` apart: on two points carrying `N / 2` each at `±d`, it allowed the force `μN`
//! with the twist `μ N d`, which no friction within each point's `μ N / 2` gives (at full force the twist must be
//! zero: the limit surface of two points is the diamond `|F| / μN + |τ| / μNd ≤ 1`; Goyal, Ruina and Papadopoulos,
//! "Planar sliding with dry friction", *Wear* 143, 1991).

use super::{Ends, Row};
use crate::lone::bundle::{AXES, Arm, Point};
use crate::lone::wide::{LANES, Mask, WSym, WVec, Wide, part};
use crate::solve::disk_block;

/// A point's share of a sticking patch may stand this far past its disk, relatively, and still be taken: rounding in
/// the spread of a patch exactly at its limit.
pub(super) const AT_LIMIT: f64 = 1e-12;

/// The rows along the friction directions at an anchor `(ra, rb)`, each with its responses.
#[inline(always)]
pub(super) fn rows(ra: &WVec, rb: &WVec, inv_inertia: &[WSym; 2]) -> (Row, Row) {
    let [ka, kb] = inv_inertia;
    let row = |axes| {
        let (a, b) = (Arm::new(ra, axes), Arm::new(rb, axes));
        Row { j: axes.0, a, b, ia: a.response(ka), ib: b.response(kb) }
    };
    let [_, along_t1, along_t2] = AXES;
    (row(along_t1), row(along_t2))
}

/// The 2 × 2 block of a pair of friction rows: `(k11, k12, k22)`.
#[inline(always)]
pub(super) fn block(e: &Ends, r1: &Row, r2: &Row) -> (Wide, Wide, Wide) {
    (
        e.ims + r1.a.dot(&r1.ia) + r1.b.dot(&r1.ib),
        r1.a.dot(&r2.ia) + r1.b.dot(&r2.ib),
        e.ims + r2.a.dot(&r2.ia) + r2.b.dot(&r2.ib),
    )
}

/// The patch as a whole: its centre of pressure on each side, each point's offset from it in the friction plane, the
/// total load, `Σ λ_n,i |d_i|²`, and the twist's angular axis on each side (see [`Patch::twist_axis`]).
pub(super) struct Patch<const N: usize> {
    pub(super) ca: WVec,
    pub(super) cb: WVec,
    pub(super) offsets: [(Wide, Wide); N],
    pub(super) load: Wide,
    pub(super) spread: Wide,
    pub(super) ma: WVec,
    pub(super) mb: WVec,
}

impl<const N: usize> Patch<N> {
    #[inline(always)]
    pub(super) fn new(points: &[Point; N], has: &[Mask; N], used: usize) -> Self {
        let (mut load, mut ca, mut cb) = (Wide::ZERO, WVec::ZERO, WVec::ZERO);
        for (q, &on) in points.iter().zip(has).take(used) {
            let [lambda_n, ..] = q.lambda;
            let n = Wide::select(on, lambda_n.max(Wide::ZERO), Wide::ZERO);
            load = load + n;
            ca = ca + q.ra.scale(n);
            cb = cb + q.rb.scale(n);
        }
        let inv = Wide::select(load.gt(Wide::ZERO), Wide::splat(1.0).over(load), Wide::ZERO);
        let (ca, cb) = (ca.scale(inv), cb.scale(inv));
        let mut offsets = [(Wide::ZERO, Wide::ZERO); N];
        let mut spread = Wide::ZERO;
        for ((q, &on), off) in points.iter().zip(has).zip(&mut offsets).take(used) {
            let [lambda_n, ..] = q.lambda;
            let n = Wide::select(on, lambda_n.max(Wide::ZERO), Wide::ZERO);
            let (d1, d2) = (part(&q.ra, 1) - part(&ca, 1), part(&q.ra, 2) - part(&ca, 2));
            *off = (Wide::select(on, d1, Wide::ZERO), Wide::select(on, d2, Wide::ZERO));
            spread = spread + n * (d1 * d1 + d2 * d2);
        }
        let inv_spread = Wide::select(spread.gt(Wide::ZERO), Wide::splat(1.0).over(spread), Wide::ZERO);
        let ma = Self::twist_axis(points, has, used, (&offsets, inv_spread), |q| (q.ra, ca));
        let mb = Self::twist_axis(points, has, used, (&offsets, inv_spread), |q| (q.rb, cb));
        Self { ca, cb, offsets, load, spread, ma, mb }
    }

    /// The angular impulse a unit twist of the spread gives one side, in the contact frame: the spread puts
    /// `t_i = λ_n,i (n × d_i) / Σ λ_n,j |d_j|²` on each point, whose moment about that side's centre of mass is
    /// `Σ (r_i − c) × t_i` (their sum is zero, as the centre is the loads' mean). With every anchor in one plane
    /// normal to `n` it is `n` itself; a point standing `δ` off that plane adds `−λ_n δ (d₁, d₂) / Σ λ_n |d|²` about
    /// the plane's axes, a moment a pure twist row leaves out, and the sticking solve then pushed points that had no
    /// slip (round 15 review, finding 2). Its dot product with the side's angular velocity is the twist the spread
    /// reads, so the 3 × 3 block built on it is the spread's own Galerkin block `Bᵀ A B` (`B` the spread's three
    /// columns, `A` the points' friction rows).
    #[inline(always)]
    fn twist_axis(
        points: &[Point; N],
        has: &[Mask; N],
        used: usize,
        (offsets, inv_spread): (&[(Wide, Wide); N], Wide),
        side: impl Fn(&Point) -> (WVec, WVec),
    ) -> WVec {
        let mut m = WVec::ZERO;
        for ((q, &on), &(d1, d2)) in points.iter().zip(has).zip(offsets).take(used) {
            let [normal, ..] = q.lambda;
            let n = Wide::select(on, normal.max(Wide::ZERO), Wide::ZERO) * inv_spread;
            let (r, c) = side(q);
            let d = r - c;
            // `d × (0, −d₂, d₁)`, in the frame's axes (the normal first).
            let (r0, r1, r2) = (part(&d, 0), part(&d, 1), part(&d, 2));
            let cross = WVec { x: r1 * d1 + r2 * d2, y: -(r0 * d1), z: -(r0 * d2) };
            m = m + cross.scale(n);
        }
        m
    }
}

/// The points' drifts along the friction directions as the patch's own motion: their best fit at the centre of pressure
/// (load-weighted), two speeds and a turn.
#[inline(always)]
pub(super) fn drift<const N: usize>(points: &[Point; N], has: &[Mask; N], p: &Patch<N>, used: usize) -> [Wide; 3] {
    fit(points, has, p, used, |q| {
        let [_, drift1, drift2] = q.drift;
        (drift1, drift2)
    })
}

/// The best fit of the patch's own motion, two speeds at the centre of pressure and a turn, to each point's `value` along
/// the friction directions, weighted by the points' loads: what the spread of a force and a twist on them reads.
#[inline(always)]
pub(super) fn fit<const N: usize>(
    points: &[Point; N],
    has: &[Mask; N],
    p: &Patch<N>,
    used: usize,
    value: impl Fn(&Point) -> (Wide, Wide),
) -> [Wide; 3] {
    let (one, zero) = (Wide::splat(1.0), Wide::ZERO);
    let inv_load = Wide::select(p.load.gt(zero), one.over(p.load), zero);
    let inv_spread = Wide::select(p.spread.gt(zero), one.over(p.spread), zero);
    let (mut g1, mut g2) = (zero, zero);
    for (q, &on) in points.iter().zip(has).take(used) {
        let ([lambda_n, ..], (v1, v2)) = (q.lambda, value(q));
        let n = Wide::select(on, lambda_n.max(zero), zero);
        g1 = g1 + v1 * n;
        g2 = g2 + v2 * n;
    }
    let (g1, g2) = (g1 * inv_load, g2 * inv_load);
    let mut turn = zero;
    for ((q, &on), &(d1, d2)) in points.iter().zip(has).zip(&p.offsets).take(used) {
        let ([lambda_n, ..], (v1, v2)) = (q.lambda, value(q));
        let n = Wide::select(on, lambda_n.max(zero), zero);
        turn = turn + n * (d1 * (v2 - g2) - d2 * (v1 - g1));
    }
    [g1, g2, turn * inv_spread]
}

/// Each point's two friction rows and their 2 × 2 block, for a pass (the anchors and inertias hold through it).
pub(super) type Rows<const N: usize> = [(Row, Row, (Wide, Wide, Wide)); N];

/// [`Rows`] for the first `used` of `points` (the rest a still point's).
#[cfg(test)]
#[inline(always)]
pub(super) fn point_rows<const N: usize>(
    e: &Ends,
    points: &[Point; N],
    inv_inertia: &[WSym; 2],
    used: usize,
) -> Rows<N> {
    point_rows_of(e, points, inv_inertia, used)
}

#[inline(always)]
fn point_rows_of<const N: usize>(e: &Ends, points: &[Point; N], inv_inertia: &[WSym; 2], used: usize) -> Rows<N> {
    let of = |q: &Point| {
        let (r1, r2) = rows(&q.ra, &q.rb, inv_inertia);
        let k = block(e, &r1, &r2);
        (r1, r2, k)
    };
    let unused = of(&Point::default());
    core::array::from_fn(|i| match points.get(i) {
        Some(q) if i < used => of(q),
        _ => unused,
    })
}

/// Solves the friction of the points `points` (the first `used`; lane `k`'s present where `has[k]`), after their
/// normals, with friction coefficient `friction` and the drift folded in by `fold`. Computes `point_rows` lazily only
/// when at least one lane slides past its Coulomb cone.
#[inline(always)]
pub(super) fn friction<const N: usize>(
    e: &mut Ends,
    (points, point_rows): (&mut [Point; N], &mut Option<Rows<N>>),
    has: &[Mask; N],
    used: usize,
    friction: Wide,
    fold: Wide,
    inv_inertia: &[WSym; 2],
) {
    let (one, zero) = (Wide::splat(1.0), Wide::ZERO);
    let p = Patch::new(points, has, used);
    let loaded = p.load.gt(zero);
    let twisting = p.spread.gt(zero);
    let inv_load = Wide::select(loaded, one.over(p.load), zero);
    let inv_spread = Wide::select(twisting, one.over(p.spread), zero);
    let [g1, g2, turn] = drift(points, has, &p, used);

    // The sticking wrench: the 3 × 3 block of the force rows at the centre and the twist (without a spread the twist
    // is no row: its block decouples, its answer zero).
    let (r1, r2) = rows(&p.ca, &p.cb, inv_inertia);
    let (k11, k12, k22) = block(e, &r1, &r2);
    let [ia, ib] = inv_inertia;
    let (ka, kb) = (ia.mul(p.ma), ib.mul(p.mb));
    let k33 = Wide::select(twisting, p.ma.dot(ka) + p.mb.dot(kb), one);
    let k13 = Wide::select(twisting, r1.a.dot(&ka) + r1.b.dot(&kb), zero);
    let k23 = Wide::select(twisting, r2.a.dot(&ka) + r2.b.dot(&kb), zero);
    let v1 = e.row_velocity(&r1) + g1 * fold;
    let v2 = e.row_velocity(&r2) + g2 * fold;
    let v3 = Wide::select(twisting, p.mb.dot(e.wb) - p.ma.dot(e.wa) + turn * fold, zero);
    let (c11, c12, c13) = (k22 * k33 - k23 * k23, k13 * k23 - k12 * k33, k12 * k23 - k22 * k13);
    let (c22, c23, c33) = (k11 * k33 - k13 * k13, k12 * k13 - k11 * k23, k11 * k22 - k12 * k12);
    let det = k11 * c11 + k12 * c12 + k13 * c13;
    let solvable = loaded.and(det.gt(zero));
    let inv_det = Wide::select(solvable, one.over(det), zero);
    let x1 = (c11 * v1 + c12 * v2 + c13 * v3) * inv_det;
    let x2 = (c12 * v1 + c22 * v2 + c23 * v3) * inv_det;
    let x3 = (c13 * v1 + c23 * v2 + c33 * v3) * inv_det;
    // The correction is the spread of `−x` added to each point's old impulse: a correction on the spread's three
    // columns alone, as the coarse step is on the normals'. Replacing the old impulses by the spread of their own
    // force and twist less `x` took back whatever of them the spread cannot hold (old impulses standing apart along
    // the normal carry a moment about the friction plane's axes), a push at zero slip (the round 16 review, finding 7).
    let x3 = Wide::select(twisting, x3, zero);
    let correction =
        |d1: Wide, d2: Wide| (-(x1 * inv_load - x3 * d2 * inv_spread), -(x2 * inv_load + x3 * d1 * inv_spread));
    // Whether every point stays within its disk with it.
    let mu2 = friction * friction * Wide::splat(1.0 + AT_LIMIT);
    let mut within = solvable;
    for ((q, &on), &(d1, d2)) in points.iter().zip(has).zip(&p.offsets).take(used) {
        let [lambda_n, lambda1, lambda2] = q.lambda;
        let n = lambda_n.max(zero);
        let (a1, a2) = correction(d1, d2);
        let (t1, t2) = (lambda1 + n * a1, lambda2 + n * a2);
        within = within.and(Wide::select(on, t1 * t1 + t2 * t2, zero).gt(mu2 * n * n).not());
    }
    // Unloaded lanes hold no friction; sticking lanes take the spread; the rest slide point by point.
    let slides = loaded.and(within.not());

    // Fast path when no lane slides: apply the exact net sticking wrench `(−x1, −x2, −x3)` directly at the centre of
    // pressure (mathematically identical to summing the per-point pushes) and only clear unloaded lanes' old friction.
    if !slides.any() {
        apply_sticking(
            e,
            points,
            has,
            &p.offsets,
            used,
            within,
            twisting,
            (&r1, &r2, ka, kb),
            (x1, x2, x3),
            correction,
            inv_inertia,
        );
        return;
    }

    let rows_ref = point_rows.get_or_insert_with(|| point_rows_of(e, points, inv_inertia, used));
    apply_sliding(
        e,
        points,
        rows_ref,
        has,
        &p.offsets,
        used,
        (within, slides, twisting),
        (&r1, &r2, ka, kb),
        (x1, x2, x3),
        (friction, fold),
        correction,
    );
}

#[inline(always)]
#[expect(clippy::too_many_arguments, reason = "SIMD inner sticking push over split bundle state")]
fn apply_sticking<const N: usize>(
    e: &mut Ends,
    points: &mut [Point; N],
    has: &[Mask; N],
    offsets: &[(Wide, Wide); N],
    used: usize,
    within: Mask,
    twisting: Mask,
    (r1, r2, ka, kb): (&Row, &Row, WVec, WVec),
    (x1, x2, x3): (Wide, Wide, Wide),
    correction: impl Fn(Wide, Wide) -> (Wide, Wide),
    inv_inertia: &[WSym; 2],
) {
    let zero = Wide::ZERO;
    for ((q, &on), &(d1, d2)) in points.iter_mut().zip(has).zip(offsets).take(used) {
        let [lambda_n, old1, old2] = q.lambda;
        let n = lambda_n.max(zero);
        let (a1, a2) = correction(d1, d2);
        let new1 = Wide::select(on, Wide::select(within, old1 + n * a1, zero), old1);
        let new2 = Wide::select(on, Wide::select(within, old2 + n * a2, zero), old2);
        let dropped = on.and(within.not()).and(old1.ne(zero).or(old2.ne(zero)));
        q.lambda = [lambda_n, new1, new2];
        if dropped.any() {
            let (pr1, pr2) = rows(&q.ra, &q.rb, inv_inertia);
            e.push(&pr1, Wide::select(dropped, -old1, zero));
            e.push(&pr2, Wide::select(dropped, -old2, zero));
        }
    }
    if within.any() {
        e.push(r1, Wide::select(within, -x1, zero));
        e.push(r2, Wide::select(within, -x2, zero));
        let tx = Wide::select(within.and(twisting), x3, zero);
        e.wa = e.wa + ka.scale(tx);
        e.wb = e.wb - kb.scale(tx);
    }
}

#[inline(always)]
#[expect(clippy::too_many_arguments, reason = "SIMD inner sliding push over split bundle state")]
fn apply_sliding<const N: usize>(
    e: &mut Ends,
    points: &mut [Point; N],
    rows_ref: &Rows<N>,
    has: &[Mask; N],
    offsets: &[(Wide, Wide); N],
    used: usize,
    (within, slides, twisting): (Mask, Mask, Mask),
    (cr1, cr2, ka, kb): (&Row, &Row, WVec, WVec),
    (x1, x2, x3): (Wide, Wide, Wide),
    (friction, fold): (Wide, Wide),
    correction: impl Fn(Wide, Wide) -> (Wide, Wide),
) {
    let zero = Wide::ZERO;
    let non_stick = within.not();
    let (solved_2pt, schur1, schur2) =
        super::schur::solve_two_point(e, points, rows_ref, has, used, (slides, friction, fold));
    let pgs_slides = slides.and(solved_2pt.not());
    for ((((q, &on), &(d1, d2)), &(r1, r2, (k11, k12, k22))), (&s1, &s2)) in
        points.iter_mut().zip(has).zip(offsets).zip(rows_ref.iter()).zip(schur1.iter().zip(&schur2)).take(used)
    {
        let [lambda_n, old1, old2] = q.lambda;
        let n = lambda_n.max(zero);
        let (a1, a2) = correction(d1, d2);
        let (stick1, stick2) = (Wide::select(within, old1 + n * a1, zero), Wide::select(within, old2 + n * a2, zero));
        // Sliding: two-point Schur lanes take their exact simultaneous answer; the rest solve point by point.
        let (mut new1, mut new2) = (Wide::select(solved_2pt, s1, stick1), Wide::select(solved_2pt, s2, stick2));
        if pgs_slides.and(on).any() {
            let [_, drift1, drift2] = q.drift;
            let u1 = e.row_velocity(&r1) + drift1 * fold;
            let u2 = e.row_velocity(&r2) + drift2 * fold;
            let (lim, l1, l2) = ((friction * n).lanes(), old1.lanes(), old2.lanes());
            let (u1, u2, (k11, k12, k22)) = (u1.lanes(), u2.lanes(), (k11.lanes(), k12.lanes(), k22.lanes()));
            let (mut a, mut b) = (new1.lanes(), new2.lanes());
            let mask = pgs_slides.and(on);
            for i in 0..LANES {
                if !mask.lane(i) {
                    continue;
                }
                let get = |v: &[f64; LANES]| v.get(i).copied().unwrap_or(0.0);
                let k = [get(&k11), get(&k12), get(&k22)];
                let (x, y) = disk_block([get(&l1), get(&l2)], [get(&u1), get(&u2)], k, get(&lim));
                if let (Some(sa), Some(sb)) = (a.get_mut(i), b.get_mut(i)) {
                    (*sa, *sb) = (x, y);
                }
            }
            (new1, new2) = (Wide::new(a), Wide::new(b));
        }
        let (new1, new2) = (Wide::select(on, new1, old1), Wide::select(on, new2, old2));
        // Sticking lanes apply their net wrench at the centre of pressure below so they are bit-identical
        // whether or not a sibling lane in the bundle slides.
        let (d1, d2) = (Wide::select(non_stick, new1 - old1, zero), Wide::select(non_stick, new2 - old2, zero));
        e.push(&r1, d1);
        e.push(&r2, d2);
        q.lambda = [lambda_n, new1, new2];
    }
    if within.any() {
        e.push(cr1, Wide::select(within, -x1, zero));
        e.push(cr2, Wide::select(within, -x2, zero));
        let tx = Wide::select(within.and(twisting), x3, zero);
        e.wa = e.wa + ka.scale(tx);
        e.wb = e.wb - kb.scale(tx);
    }
}

#[cfg(test)]
mod tests;
