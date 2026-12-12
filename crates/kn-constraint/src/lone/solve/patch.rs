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
const AT_LIMIT: f64 = 1e-12;

/// The rows along the friction directions at an anchor `(ra, rb)`, each with its responses.
#[inline(always)]
fn rows(ra: &WVec, rb: &WVec, inv_inertia: &[WSym; 2]) -> (Row, Row) {
    let row = |axes| {
        let (a, b) = (Arm::new(ra, axes), Arm::new(rb, axes));
        Row { j: axes.0, a, b, ia: a.response(&inv_inertia[0]), ib: b.response(&inv_inertia[1]) }
    };
    (row(AXES[1]), row(AXES[2]))
}

/// The 2 × 2 block of a pair of friction rows: `(k11, k12, k22)`.
#[inline(always)]
fn block(e: &Ends, r1: &Row, r2: &Row) -> (Wide, Wide, Wide) {
    (
        e.ims + r1.a.dot(&r1.ia) + r1.b.dot(&r1.ib),
        r1.a.dot(&r2.ia) + r1.b.dot(&r2.ib),
        e.ims + r2.a.dot(&r2.ia) + r2.b.dot(&r2.ib),
    )
}

/// The patch as a whole: its centre of pressure on each side, each point's offset from it in the friction plane, the
/// total load, `Σ λ_n,i |d_i|²`, and the twist's angular axis on each side (see [`Patch::twist_axis`]).
struct Patch<const N: usize> {
    ca: WVec,
    cb: WVec,
    offsets: [(Wide, Wide); N],
    load: Wide,
    spread: Wide,
    ma: WVec,
    mb: WVec,
}

impl<const N: usize> Patch<N> {
    #[inline(always)]
    fn new(points: &[Point; N], has: &[Mask; N], used: usize) -> Self {
        let (mut load, mut ca, mut cb) = (Wide::ZERO, WVec::ZERO, WVec::ZERO);
        for (q, &on) in points.iter().zip(has).take(used) {
            let n = Wide::select(on, q.lambda[0].max(Wide::ZERO), Wide::ZERO);
            load = load + n;
            ca = ca + q.ra.scale(n);
            cb = cb + q.rb.scale(n);
        }
        let inv = Wide::select(load.gt(Wide::ZERO), Wide::splat(1.0).over(load), Wide::ZERO);
        let (ca, cb) = (ca.scale(inv), cb.scale(inv));
        let mut offsets = [(Wide::ZERO, Wide::ZERO); N];
        let mut spread = Wide::ZERO;
        for ((q, &on), off) in points.iter().zip(has).zip(&mut offsets).take(used) {
            let n = Wide::select(on, q.lambda[0].max(Wide::ZERO), Wide::ZERO);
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

/// Each point's two friction rows and their 2 × 2 block, for a pass (the anchors and inertias hold through it).
pub(super) type Rows<const N: usize> = [(Row, Row, (Wide, Wide, Wide)); N];

/// [`Rows`] for the first `used` of `points` (the rest a still point's).
#[inline(always)]
pub(super) fn point_rows<const N: usize>(
    e: &Ends,
    points: &[Point; N],
    inv_inertia: &[WSym; 2],
    used: usize,
) -> Rows<N> {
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

/// Solves the friction of the points `points` (the first `used`; lane `k`'s present where `has[k]`, its rows
/// `point_rows`), after their normals, with friction coefficient `friction` and the drift folded in by `fold`.
#[inline(always)]
pub(super) fn friction<const N: usize>(
    e: &mut Ends,
    (points, point_rows): (&mut [Point; N], &Rows<N>),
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
    // The drifts' best fit at the centre of pressure (load-weighted).
    let (mut g1, mut g2) = (zero, zero);
    for (q, &on) in points.iter().zip(has).take(used) {
        let n = Wide::select(on, q.lambda[0].max(zero), zero);
        g1 = g1 + q.drift[1] * n;
        g2 = g2 + q.drift[2] * n;
    }
    let (g1, g2) = (g1 * inv_load, g2 * inv_load);
    let mut turn = zero;
    for ((q, &on), &(d1, d2)) in points.iter().zip(has).zip(&p.offsets).take(used) {
        let n = Wide::select(on, q.lambda[0].max(zero), zero);
        turn = turn + n * (d1 * (q.drift[2] - g2) - d2 * (q.drift[1] - g1));
    }
    let turn = turn * inv_spread;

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
        let n = q.lambda[0].max(zero);
        let (a1, a2) = correction(d1, d2);
        let (t1, t2) = (q.lambda[1] + n * a1, q.lambda[2] + n * a2);
        within = within.and(Wide::select(on, t1 * t1 + t2 * t2, zero).gt(mu2 * n * n).not());
    }
    // Unloaded lanes hold no friction; sticking lanes take the spread; the rest slide point by point.
    let slides = loaded.and(within.not());

    for (((q, &on), &(d1, d2)), &(r1, r2, (k11, k12, k22))) in
        points.iter_mut().zip(has).zip(&p.offsets).zip(point_rows).take(used)
    {
        let n = q.lambda[0].max(zero);
        let (old1, old2) = (q.lambda[1], q.lambda[2]);
        let (a1, a2) = correction(d1, d2);
        let (stick1, stick2) = (Wide::select(within, old1 + n * a1, zero), Wide::select(within, old2 + n * a2, zero));
        // Sliding: this point alone on its disk, from the velocity the points before it left.
        let (mut new1, mut new2) = (stick1, stick2);
        if slides.and(on).any() {
            let u1 = e.row_velocity(&r1) + q.drift[1] * fold;
            let u2 = e.row_velocity(&r2) + q.drift[2] * fold;
            let (lim, l1, l2) = ((friction * n).lanes(), old1.lanes(), old2.lanes());
            let (u1, u2, (k11, k12, k22)) = (u1.lanes(), u2.lanes(), (k11.lanes(), k12.lanes(), k22.lanes()));
            let (mut a, mut b) = (new1.lanes(), new2.lanes());
            let mask = slides.and(on);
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
        let (d1, d2) = (new1 - old1, new2 - old2);
        e.push(&r1, d1);
        e.push(&r2, d2);
        q.lambda[1] = new1;
        q.lambda[2] = new2;
    }
}

#[cfg(test)]
mod tests;
