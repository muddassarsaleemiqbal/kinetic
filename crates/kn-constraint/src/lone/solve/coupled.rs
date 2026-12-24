//! Coupled 6×6 rigid-patch solve for the relaxing pass: solves the three normal rigid modes (`Coarse`) and the
//! three tangential sticking modes (`Patch`) simultaneously via a symmetric 6×6 `LDLᵀ` factorisation.
//!
//! On a box face whose normal lever arms couple with friction through pitching torque, alternating normal and tangent
//! solves has spectral radius `ρ ≈ 0.60` (7+ sweeps on cubes, 20–32 on tall boxes). Solving the coupled 6×6 Galerkin
//! system eliminates that cross-coupling completely, converging sticking patches in a single sweep whenever every
//! point stays non-negative in normal impulse and within its Coulomb disk `|tᵢ| ≤ μ λₙ,ᵢ`. The step is all or
//! nothing: a lane where a corner would lift (`λₙ + Δλₙ < 0`) or a point would slide past its disk takes none of it
//! and falls back to the monotone coarse + point-wise PGS sweep. (A ratio-test line search, stepping to the first
//! bound reached, was measured on scene H and dropped: sweeps 19,261 → 25,364, no time gained; decisions §44.)

use super::coarse::Coarse;
use super::patch::{self, Patch};
use super::{Ends, Row, speculative};
use crate::lone::bundle::Point;
use crate::lone::wide::{Mask, WSym, WVec, Wide};
use crate::solve::Soft;

/// Tolerance past a point's Coulomb disk still accepted as sticking (rounding at the cone boundary).
const AT_LIMIT: f64 = 1e-12;

/// Symmetric 6×6 lower-triangular matrix in SIMD lanes (`a_{ij}` for `i >= j`).
struct Sym6 {
    a00: Wide,
    a10: Wide,
    a11: Wide,
    a20: Wide,
    a21: Wide,
    a22: Wide,
    a30: Wide,
    a31: Wide,
    a32: Wide,
    a33: Wide,
    a40: Wide,
    a41: Wide,
    a42: Wide,
    a43: Wide,
    a44: Wide,
    a50: Wide,
    a51: Wide,
    a52: Wide,
    a53: Wide,
    a54: Wide,
    a55: Wide,
}

/// Solves a symmetric positive-definite 6×6 system `a * x = -rhs` via unrolled `LDLᵀ` across SIMD lanes.
/// Returns `(x, ok)` where `ok` is set in lanes whose pivots all stayed strictly positive.
#[inline(always)]
fn solve6(a: &Sym6, rhs: [Wide; 6]) -> ([Wide; 6], Mask) {
    let (zero, one, eps) = (Wide::ZERO, Wide::splat(1.0), Wide::splat(1e-18));
    let mut ok = Mask::default().not();
    let mut pivot = |diag: Wide| -> (Wide, Wide) {
        let pos = diag.gt(eps);
        ok = ok.and(pos);
        (diag, Wide::select(pos, one.over(Wide::select(pos, diag, one)), zero))
    };

    let (d0, i0) = pivot(a.a00);
    let (l10, l20, l30, l40, l50) = (a.a10 * i0, a.a20 * i0, a.a30 * i0, a.a40 * i0, a.a50 * i0);

    let (d1, i1) = pivot(a.a11 - l10 * l10 * d0);
    let l21 = (a.a21 - l20 * l10 * d0) * i1;
    let l31 = (a.a31 - l30 * l10 * d0) * i1;
    let l41 = (a.a41 - l40 * l10 * d0) * i1;
    let l51 = (a.a51 - l50 * l10 * d0) * i1;

    let (d2, i2) = pivot(a.a22 - l20 * l20 * d0 - l21 * l21 * d1);
    let l32 = (a.a32 - l30 * l20 * d0 - l31 * l21 * d1) * i2;
    let l42 = (a.a42 - l40 * l20 * d0 - l41 * l21 * d1) * i2;
    let l52 = (a.a52 - l50 * l20 * d0 - l51 * l21 * d1) * i2;

    let (d3, i3) = pivot(a.a33 - l30 * l30 * d0 - l31 * l31 * d1 - l32 * l32 * d2);
    let l43 = (a.a43 - l40 * l30 * d0 - l41 * l31 * d1 - l42 * l32 * d2) * i3;
    let l53 = (a.a53 - l50 * l30 * d0 - l51 * l31 * d1 - l52 * l32 * d2) * i3;

    let (d4, i4) = pivot(a.a44 - l40 * l40 * d0 - l41 * l41 * d1 - l42 * l42 * d2 - l43 * l43 * d3);
    let l54 = (a.a54 - l50 * l40 * d0 - l51 * l41 * d1 - l52 * l42 * d2 - l53 * l43 * d3) * i4;

    let (_, i5) = pivot(a.a55 - l50 * l50 * d0 - l51 * l51 * d1 - l52 * l52 * d2 - l53 * l53 * d3 - l54 * l54 * d4);

    let [r0, r1, r2, r3, r4, r5] = rhs;
    let y0 = -r0;
    let y1 = -r1 - l10 * y0;
    let y2 = -r2 - l20 * y0 - l21 * y1;
    let y3 = -r3 - l30 * y0 - l31 * y1 - l32 * y2;
    let y4 = -r4 - l40 * y0 - l41 * y1 - l42 * y2 - l43 * y3;
    let y5 = -r5 - l50 * y0 - l51 * y1 - l52 * y2 - l53 * y3 - l54 * y4;

    let x5 = y5 * i5;
    let x4 = y4 * i4 - l54 * x5;
    let x3 = y3 * i3 - l43 * x4 - l53 * x5;
    let x2 = y2 * i2 - l32 * x3 - l42 * x4 - l52 * x5;
    let x1 = y1 * i1 - l21 * x2 - l31 * x3 - l41 * x4 - l51 * x5;
    let x0 = y0 * i0 - l10 * x1 - l20 * x2 - l30 * x3 - l40 * x4 - l50 * x5;
    ([x0, x1, x2, x3, x4, x5], ok)
}

/// What a pass's rows ask for beyond `J v = 0`: in the biased pass the free motion's drift over the substep (`fold`, one
/// over it), and the soft rows' mass and impulse scales; in the relaxing one nothing (`0`, `1` and `0`).
#[derive(Clone, Copy)]
pub(super) struct Asked {
    pub(super) h: f64,
    pub(super) soft: Soft,
    pub(super) fold: Wide,
    pub(super) ms: Wide,
    pub(super) is: Wide,
}

/// Assembled tangent basis and 6×6 coupled system for a patch.
struct System {
    g: Sym6,
    rhs: [Wide; 6],
    r1: Row,
    r2: Row,
    ka: WVec,
    kb: WVec,
}

#[inline(always)]
#[expect(clippy::too_many_arguments, reason = "SIMD inner assembly over split bundle state")]
fn assemble<const BIAS: bool, const N: usize>(
    e: &Ends,
    points: &[Point; N],
    normals: &[Row; N],
    active: &[Mask; N],
    separations: &[Wide; N],
    used: usize,
    inv_inertia: &[WSym; 2],
    coarse: &Coarse<N>,
    p: &Patch<N>,
    twisting: Mask,
    asked: Asked,
) -> System {
    let Asked { h, soft, fold, ms, is } = asked;
    let (zero, one) = (Wide::ZERO, Wide::splat(1.0));
    let (mut ta0, mut ta1, mut ta2) = (WVec::ZERO, WVec::ZERO, WVec::ZERO);
    let (mut tb0, mut tb1, mut tb2) = (WVec::ZERO, WVec::ZERO, WVec::ZERO);
    let (mut rn0, mut rn1, mut rn2) = (zero, zero, zero);
    // A soft row's condition over its mass scale, `v + b + (i_s / m_s) k_ii λ = 0`, keeps the system symmetric: the friction
    // rows are rigid in both passes.
    let give = if BIAS { is.over(ms) } else { zero };
    for ((((q, r), &on), &s), (&[c0, c1, c2], &kii)) in
        points.iter().zip(normals).zip(active).zip(separations).zip(coarse.c.iter().zip(&coarse.kd)).take(used)
    {
        let (bias_v, _, _) = speculative(s, h, BIAS, soft);
        let mut vi = e.row_velocity(r) + bias_v;
        if BIAS {
            let ([load, ..], [drift, ..]) = (q.lambda, q.drift);
            vi = vi + drift * fold + give * kii * load;
        }
        let vi = Wide::select(on, vi, zero);
        let (ra, rb) = (r.a.vector(), r.b.vector());
        ta0 = ta0 + ra.scale(c0);
        ta1 = ta1 + ra.scale(c1);
        ta2 = ta2 + ra.scale(c2);
        tb0 = tb0 + rb.scale(c0);
        tb1 = tb1 + rb.scale(c1);
        tb2 = tb2 + rb.scale(c2);
        rn0 = rn0 + c0 * vi;
        rn1 = rn1 + c1 * vi;
        rn2 = rn2 + c2 * vi;
    }

    let (r1, r2) = patch::rows(&p.ca, &p.cb, inv_inertia);
    let (k11, k12, k22) = patch::block(e, &r1, &r2);
    let [ia, ib] = inv_inertia;
    let (ka, kb) = (ia.mul(p.ma), ib.mul(p.mb));
    let k33 = Wide::select(twisting, p.ma.dot(ka) + p.mb.dot(kb), one);
    let k13 = Wide::select(twisting, r1.a.dot(&ka) + r1.b.dot(&kb), zero);
    let k23 = Wide::select(twisting, r2.a.dot(&ka) + r2.b.dot(&kb), zero);
    let (mut v1, mut v2) = (e.row_velocity(&r1), e.row_velocity(&r2));
    let mut v3 = p.mb.dot(e.wb) - p.ma.dot(e.wa);
    if BIAS {
        let [g1, g2, turn] = patch::drift(points, active, p, used);
        (v1, v2, v3) = (v1 + g1 * fold, v2 + g2 * fold, v3 + turn * fold);
    }
    let v3 = Wide::select(twisting, v3, zero);

    let [k1, k2] = coarse.keep;
    let unit = if BIAS { one.over(ms) } else { one };
    let scale = |g: Wide| if BIAS { g * unit } else { g };
    let [[g00, _, _], [g10, g11, _], [g20, g21, g22]] = coarse.gk.map(|row| row.map(scale));
    let cross = |on: Mask, ta: WVec, tb: WVec| {
        (
            Wide::select(on, ta.dot(r1.ia) + tb.dot(r1.ib), zero),
            Wide::select(on, ta.dot(r2.ia) + tb.dot(r2.ib), zero),
            Wide::select(on.and(twisting), ta.dot(ka) + tb.dot(kb), zero),
        )
    };
    let (a30, a40, a50) = cross(Mask::default().not(), ta0, tb0);
    let (a31, a41, a51) = cross(k1, ta1, tb1);
    let (a32, a42, a52) = cross(k2, ta2, tb2);

    let g = Sym6 {
        a00: g00,
        a10: g10,
        a11: g11,
        a20: g20,
        a21: g21,
        a22: g22,
        a30,
        a31,
        a32,
        a33: k11,
        a40,
        a41,
        a42,
        a43: k12,
        a44: k22,
        a50,
        a51,
        a52,
        a53: k13,
        a54: k23,
        a55: k33,
    };
    let rhs = [rn0, Wide::select(k1, rn1, zero), Wide::select(k2, rn2, zero), v1, v2, v3];
    System { g, rhs, r1, r2, ka, kb }
}

/// Attempts a coupled 6×6 normal+tangent sticking step, in either pass (`asked`), for lanes in `todo` (not yet stopped).
/// A lane takes the whole step only when every point stays pressed and inside its Coulomb disk, else none of it;
/// `e` is updated directly via the 3 normal wrenches and 3 patch tangent wrenches, without per-point tangent rows.
/// Returns `(took, full)`: the lanes that advanced, and those that took the whole step (the same lanes, as no step
/// is partial).
#[inline(always)]
#[expect(clippy::too_many_arguments, reason = "SIMD inner solver over split bundle state")]
pub(super) fn try_step<const BIAS: bool, const N: usize>(
    e: &mut Ends,
    points: &mut [Point; N],
    normals: &[Row; N],
    has: &[Mask; N],
    active: &[Mask; N],
    separations: &[Wide; N],
    used: usize,
    friction: Wide,
    inv_inertia: &[WSym; 2],
    coarse: &Coarse<N>,
    todo: Mask,
    asked: Asked,
) -> (Mask, Mask) {
    let (zero, one) = (Wide::ZERO, Wide::splat(1.0));
    let p = Patch::new(points, active, used);
    let loaded = p.load.gt(zero);
    let eligible = todo.and(coarse.on).and(loaded).and(friction.gt(zero));
    if !eligible.any() {
        return (Mask::default(), Mask::default());
    }
    let twisting = p.spread.gt(zero);
    let inv_load = Wide::select(loaded, one.over(p.load), zero);
    let inv_spread = Wide::select(twisting, one.over(p.spread), zero);

    let sys =
        assemble::<BIAS, N>(e, points, normals, active, separations, used, inv_inertia, coarse, &p, twisting, asked);
    let (dx, ok) = solve6(&sys.g, sys.rhs);
    let mut take = eligible.and(ok);
    if !take.any() {
        return (Mask::default(), Mask::default());
    }

    let [dx0, dx1, dx2, dx3, dx4, dx5] = dx;
    let dx_tw = Wide::select(twisting, dx5, zero);
    let mu2 = friction * friction * Wide::splat(1.0 + AT_LIMIT);
    let mut dn = [zero; N];
    let mut dt1 = [zero; N];
    let mut dt2 = [zero; N];
    for (((((q, &on_h), &on_a), &[c0, c1, c2]), &(d1, d2)), (sdn, (sdt1, sdt2))) in points
        .iter()
        .zip(has)
        .zip(active)
        .zip(&coarse.c)
        .zip(&p.offsets)
        .zip(dn.iter_mut().zip(dt1.iter_mut().zip(dt2.iter_mut())))
        .take(used)
    {
        let [lambda_n, lambda_t1, lambda_t2] = q.lambda;
        let w = Wide::select(on_a, lambda_n.max(zero), zero);
        let del_n = Wide::select(on_a, c0 * dx0 + c1 * dx1 + c2 * dx2, zero);
        let del_t1 = w * (dx3 * inv_load - dx_tw * d2 * inv_spread);
        let del_t2 = w * (dx4 * inv_load + dx_tw * d1 * inv_spread);
        let new_n = lambda_n + del_n;
        let new_t1 = lambda_t1 + del_t1;
        let new_t2 = lambda_t2 + del_t2;
        let non_neg = on_a.not().or(new_n.gt(Wide::splat(-1e-12)));
        let clamped_n = new_n.max(zero);
        let in_cone = Wide::select(on_a, new_t1 * new_t1 + new_t2 * new_t2, zero).gt(mu2 * clamped_n * clamped_n).not();
        let idle_clean = on_h.and(on_a.not()).not().or(lambda_n.eq_zero_or_neg(lambda_t1, lambda_t2));
        take = take.and(non_neg).and(in_cone).and(idle_clean);
        *sdn = del_n;
        *sdt1 = del_t1;
        *sdt2 = del_t2;
    }
    if !take.any() {
        return (Mask::default(), Mask::default());
    }
    for ((q, nr), (&del_n, (&del_t1, &del_t2))) in
        points.iter_mut().zip(normals).zip(dn.iter().zip(dt1.iter().zip(&dt2))).take(used)
    {
        let [old_n, old_t1, old_t2] = q.lambda;
        let new_n = Wide::select(take, (old_n + del_n).max(zero), old_n);
        e.push(nr, new_n - old_n);
        let new_t1 = Wide::select(take, old_t1 + del_t1, old_t1);
        let new_t2 = Wide::select(take, old_t2 + del_t2, old_t2);
        q.lambda = [new_n, new_t1, new_t2];
    }
    e.push(&sys.r1, Wide::select(take, dx3, zero));
    e.push(&sys.r2, Wide::select(take, dx4, zero));
    let tw = Wide::select(take, dx_tw, zero);
    e.wa = e.wa - sys.ka.scale(tw);
    e.wb = e.wb + sys.kb.scale(tw);
    (take, take)
}

trait ZeroCheck {
    fn eq_zero_or_neg(self, t1: Self, t2: Self) -> Mask;
}

impl ZeroCheck for Wide {
    #[inline(always)]
    fn eq_zero_or_neg(self, t1: Self, t2: Self) -> Mask {
        let z = Wide::ZERO;
        self.gt(z).not().and(t1.ne(z).not()).and(t2.ne(z).not())
    }
}
