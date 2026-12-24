//! A constraint's normal rows corrected together on the patch's three rigid modes before they are swept point by
//! point: a two-level method, the patch's modes its coarse space and the points' projected Gauss-Seidel its smoother
//! (Briggs, Henson and McCormick, *A Multigrid Tutorial*, 2nd ed., SIAM 2000, chapter 3; the Galerkin coarse
//! operator `Cᵀ K C`).
//!
//! A manifold's normal rows are few but coupled through their bodies: a narrow wheel's two tread points share its mass
//! and differ only by its roll, so a sweep that solves the first point first loads it more, the same one every step,
//! and the wheel leaned 0.0035 rad and steered off 0.1 m/s sideways in a second of straight rolling (#82). The rows'
//! velocities over the patch are `v_i = V + δ_i · Ω` to first order (a push `V` along the normal at the points' centre
//! and the two tilts `Ω`, `δ_i` each point's offset from the centre in the contact plane), so the coarse space is
//! spanned by `1` and the offsets' two coordinates (`C`, a column a mode; a mode the points cannot tell, as a line of
//! points cannot the tilt about its own line, is left out). Each sweep first
//! solves the rows' own conditions projected on it exactly, then sweeps the points. A row's soft step (Catto,
//! "Solver2D", 2024) settles where `m_s (v_i + b_i) + i_s k_ii λ_i = 0`, its softness scaled by its own diagonal
//! `k_ii` (`m_s`, `i_s` the step's mass and impulse scales), so the coarse step solves
//! `Cᵀ (m_s K + i_s D) C x = −Cᵀ (m_s (v + b) + i_s D λ)`, `D` the diagonal of `K`: the same fixed point the sweep
//! has, which the sweep then leaves where the patch rests flat on all its points (the coarse step is exact there),
//! and where a point lifts takes the contact's complementarity point by point. With the block's own softness, `i_s K
//! λ`, the two aimed at different answers and the sweep, in its order, undid the step.

use super::{Ends, Row, speculative};
use crate::lone::bundle::Point;
use crate::lone::wide::{Mask, WSym, Wide, part};
use crate::solve::Soft;

/// A mode whose spread is below this share of the largest is one the points cannot tell apart from none.
const FLAT: f64 = 1e-9;

/// A bundle's coarse space for one pass: each point's coordinates in it, the normal rows' block `K`, and the inverse of
/// `Cᵀ K C`, per lane.
pub(super) struct Coarse<const N: usize> {
    /// Each point's column entries `C_i = (1, δ_i · p₁, δ_i · p₂)` (zero for a point not present, and for a mode
    /// left out).
    pub(super) c: [[Wide; 3]; N],
    /// The normal rows' diagonal `k_ii`.
    pub(super) kd: [Wide; N],
    /// The symmetric 3 × 3 coarse operator `Cᵀ (m_s K + i_s D) C` (inactive modes set to identity), row-major.
    pub(super) gk: [[Wide; 3]; 3],
    /// The inverse of `Cᵀ (m_s K + i_s D) C` (its modes left out made the identity), row-major.
    g: [[Wide; 3]; 3],
    /// The inverse of `Cᵀ C` (its modes left out made the identity): the points' least-squares fit by the modes.
    fit: [[Wide; 3]; 3],
    /// The wrench that each mode's unit impulses come to (`Jᵀ C`).
    pub(super) modes: [Wrench; 3],
    /// The pass's mass scale `m_s` and the sides' inverse masses, for the steps' curvature.
    ms: Wide,
    yields: Yield,
    /// Lanes whose coarse step is taken: a present, moving patch.
    pub(super) on: Mask,
    /// Which of the two tilt modes are active.
    pub(super) keep: [Mask; 2],
}

/// What impulses along some of the normal rows come to: their sum and the moments they turn each side by, along the two
/// friction directions (a push along the normal has no moment about it).
#[derive(Clone, Copy)]
pub(super) struct Wrench {
    push: Wide,
    pub(super) a: [Wide; 2],
    pub(super) b: [Wide; 2],
}

impl Wrench {
    const ZERO: Self = Self { push: Wide::ZERO, a: [Wide::ZERO; 2], b: [Wide::ZERO; 2] };

    /// With an impulse `x` along `row` added.
    #[inline(always)]
    fn with(self, row: &Row, x: Wide) -> Self {
        let add = |[p, q]: [Wide; 2], [k, l]: [Wide; 2]| [p + k * x, q + l * x];
        Self { push: self.push + x, a: add(self.a, row.a.parts()), b: add(self.b, row.b.parts()) }
    }
}

/// The two sides' inverse mass as normal rows feel it: the sum of their inverse masses, and of each one's inverse inertia
/// the block along the friction directions, its diagonal and the entry off it.
#[derive(Clone, Copy)]
pub(super) struct Yield {
    ims: Wide,
    a: [Wide; 3],
    b: [Wide; 3],
}

impl Yield {
    #[inline(always)]
    pub(super) fn new(ims: Wide, [a, b]: &[WSym; 2]) -> Self {
        Self { ims, a: [a.yy, a.zz, a.yz], b: [b.yy, b.zz, b.yz] }
    }

    /// How the sides move under a wrench.
    #[inline(always)]
    fn to(&self, w: &Wrench) -> Wrench {
        let turn = |[yy, zz, yz]: [Wide; 3], [y, z]: [Wide; 2]| [yy * y + yz * z, yz * y + zz * z];
        Wrench { push: self.ims * w.push, a: turn(self.a, w.a), b: turn(self.b, w.b) }
    }
}

/// What one wrench works along another's motion.
#[inline(always)]
fn works(w: &Wrench, m: &Wrench) -> Wide {
    let ([ay, az], [by, bz]) = (w.a, w.b);
    let ([may, maz], [mby, mbz]) = (m.a, m.b);
    w.push * m.push + ay * may + az * maz + by * mby + bz * mbz
}

/// The inverse of a symmetric 3 × 3 `m` (row-major) and whether it is positive definite, lane by lane.
#[inline(always)]
fn inverse(m: &[[Wide; 3]; 3]) -> ([[Wide; 3]; 3], Mask) {
    let (one, zero) = (Wide::splat(1.0), Wide::ZERO);
    let [[a, b, cc], [_, d, e], [_, _, f]] = *m;
    let (x11, x12, x13) = (d * f - e * e, cc * e - b * f, b * e - d * cc);
    let (x22, x23, x33) = (a * f - cc * cc, b * cc - a * e, a * d - b * b);
    let det = a * x11 + b * x12 + cc * x13;
    let ok = det.gt(zero);
    let inv = Wide::select(ok, one.over(det), zero);
    ([[x11 * inv, x12 * inv, x13 * inv], [x12 * inv, x22 * inv, x23 * inv], [x13 * inv, x23 * inv, x33 * inv]], ok)
}

impl<const N: usize> Coarse<N> {
    /// The coarse space of `points` (the first `used`, lane `k`'s present where `has[k]`; their normal rows `rows`), for
    /// the sides' inverse masses `yields`, and the pass's mass and impulse scales (`m_s`, `i_s`; one mode a
    /// lane, see [`Coarse::step`]). The relaxing pass's rows are rigid (`i_s = 0`), and it needs the fit.
    #[inline(always)]
    pub(super) fn new<const BIAS: bool>(
        (points, rows): (&[Point; N], &[Row; N]),
        has: &[Mask; N],
        used: usize,
        (yields, ms, is): (Yield, Wide, Wide),
    ) -> Self {
        let (one, zero) = (Wide::splat(1.0), Wide::ZERO);
        let flag = |m: Mask| Wide::select(m, one, zero);
        let live = |q: &Point, on: Mask| on.and(q.mass.ne(zero));
        let (mut count, mut c1, mut c2) = (zero, zero, zero);
        for (q, &on) in points.iter().zip(has).take(used) {
            let f = flag(live(q, on));
            count = count + f;
            c1 = c1 + part(&q.ra, 1) * f;
            c2 = c2 + part(&q.ra, 2) * f;
        }
        let inv = Wide::select(count.gt(zero), one.over(count), zero);
        let (c1, c2) = (c1 * inv, c2 * inv);
        // The spread's second moments. Spread over the plane (`s₁₁ s₂₂ − s₁₂²` above `FLAT` of `(s₁₁ + s₂₂)²`) the
        // offsets' two coordinates span the tilts, in any basis; along a line, one of them, the one along which the
        // spread is larger, is proportional to the offset along the line and spans its one tilt alone.
        let (mut s11, mut s12, mut s22) = (zero, zero, zero);
        for (q, &on) in points.iter().zip(has).take(used) {
            let f = flag(live(q, on));
            let (d1, d2) = ((part(&q.ra, 1) - c1) * f, (part(&q.ra, 2) - c2) * f);
            s11 = s11 + d1 * d1;
            s12 = s12 + d1 * d2;
            s22 = s22 + d2 * d2;
        }
        let trace = s11 + s22;
        let plane = (s11 * s22 - s12 * s12).gt(Wide::splat(FLAT) * trace * trace);
        let spread = trace.gt(zero);
        // Columns: both coordinates over a plane; along a line, the larger one's only.
        let first = s11.gt(s22).or(s11.ne(s22).not());
        let (keep1, keep2) = (spread.and(plane.or(first)), spread.and(plane.or(first.not())));
        let mut c = [[zero; 3]; N];
        for ((q, &on), ci) in points.iter().zip(has).zip(&mut c).take(used) {
            let m = live(q, on);
            let (d1, d2) = (part(&q.ra, 1) - c1, part(&q.ra, 2) - c2);
            *ci = [flag(m), Wide::select(m.and(keep1), d1, zero), Wide::select(m.and(keep2), d2, zero)];
        }
        // `Cᵀ (m_s K + i_s D) C`, `K = J M⁻¹ Jᵀ`: from the wrench each mode's impulses come to, `Jᵀ C`, and how the sides move
        // under it. Found from `K` itself, an entry for each pair of points, it was a third of the biased pass's work
        // (decisions §1358).
        let mut modes = [Wrench::ZERO; 3];
        for (r, ci) in rows.iter().zip(&c).take(used) {
            for (mode, &x) in modes.iter_mut().zip(ci) {
                *mode = mode.with(r, x);
            }
        }
        let moved = modes.map(|m| yields.to(&m));
        let mut kd = [zero; N];
        if BIAS {
            for (slot, r) in kd.iter_mut().zip(rows).take(used) {
                *slot = yields.ims + r.a.dot(&r.ia) + r.b.dot(&r.ib);
            }
        }
        let entry = |a: usize, b: usize| {
            let (Some(m), Some(v)) = (modes.get(a), moved.get(b)) else { return zero };
            let mut sum = ms * works(m, v);
            if BIAS {
                for (ci, &kii) in c.iter().zip(&kd).take(used) {
                    let of = |k: usize| ci.get(k).copied().unwrap_or(zero);
                    sum = sum + is * kii * of(a) * of(b);
                }
            }
            sum
        };
        let (g10, g20, g21) = (entry(1, 0), entry(2, 0), entry(2, 1));
        let mut gk = [[entry(0, 0), g10, g20], [g10, entry(1, 1), g21], [g20, g21, entry(2, 2)]];
        let fill = |g: &mut [[Wide; 3]; 3], k: usize, kept: Mask| {
            if let Some(row) = g.get_mut(k) {
                for (b, slot) in row.iter_mut().enumerate() {
                    let unit = if b == k { one } else { zero };
                    *slot = Wide::select(kept, *slot, unit);
                }
            }
            for (b, row) in g.iter_mut().enumerate() {
                if b != k
                    && let Some(slot) = row.get_mut(k)
                {
                    *slot = Wide::select(kept, *slot, zero);
                }
            }
        };
        fill(&mut gk, 1, keep1);
        fill(&mut gk, 2, keep2);
        let (g, positive) = inverse(&gk);
        let on = count.gt(zero).and(positive);
        // `Cᵀ C`: the columns are centred, so the push's is apart from the tilts' (only needed by `warp` in relax).
        let fit = if !BIAS {
            let mut cc = [[count, zero, zero], [zero, s11, s12], [zero, s12, s22]];
            fill(&mut cc, 1, keep1);
            fill(&mut cc, 2, keep2);
            inverse(&cc).0
        } else {
            [[zero; 3]; 3]
        };
        Self { c, kd, gk, g, fit, modes, ms, yields, on, keep: [keep1, keep2] }
    }

    /// `δᵀ K δ` for impulses `δ` along the normal rows: the square of what they sum to, in the sides' inverse masses.
    #[inline(always)]
    fn bends(&self, rows: &[Row; N], delta: &[Wide; N], used: usize) -> Wide {
        let mut sum = Wrench::ZERO;
        for (r, &d) in rows.iter().zip(delta).take(used) {
            sum = sum.with(r, d);
        }
        works(&sum, &self.yields.to(&sum))
    }

    /// The warp step, in the relaxing pass: along the directions of the normal rows' loads that the patch's modes cannot
    /// see. Over a flat patch of more than three points (a face's four corners) `K` has a null space: loads that
    /// shift between the points with no net force or moment, so no velocity changes. Where the rows' targets differ
    /// along it (four corners' gaps not in one plane), no loads meet them all and the answer has a point at zero
    /// load; the sweeps moved the loads towards it some 0.0007 N s a sweep, all 32 of the relaxing pass's sweeps, and
    /// the coarse step could not, its space being the modes. Along `d = −(r − C x)`, the residuals `r` (the rows'
    /// velocities past their targets) less their least-squares fit by the modes (`x = (Cᵀ C)⁻¹ Cᵀ r`), the energy's
    /// slope is `−|r − C x|²` and its curvature `dᵀ K d` (zero in exact arithmetic for one normal), so the step goes
    /// to the energy's minimiser on the line or to the first load to reach zero, whichever is nearer: monotone, as the
    /// coarse step is (Kornhuber, *Numer. Math.* 69, 1994).
    #[inline(always)]
    pub(super) fn warp(
        &self,
        e: &mut Ends,
        (points, normals): (&mut [Point; N], &[Row; N]),
        separations: &[Wide; N],
        used: usize,
        (h, soft): (f64, Soft),
    ) {
        let zero = Wide::ZERO;
        let mut r = [zero; N];
        let mut b = [zero; 3];
        for ((n, &s), (ri, ci)) in normals.iter().zip(separations).zip(r.iter_mut().zip(&self.c)).take(used) {
            let (bias_v, _, _) = speculative(s, h, false, soft);
            let [c0, ..] = *ci;
            *ri = Wide::select(c0.ne(zero), e.row_velocity(n) + bias_v, zero);
            for (slot, &cia) in b.iter_mut().zip(ci) {
                *slot = *slot + cia * *ri;
            }
        }
        let [b0, b1, b2] = b;
        let x: [Wide; 3] = core::array::from_fn(|a| {
            let [f0, f1, f2] = self.fit.get(a).copied().unwrap_or([zero; 3]);
            f0 * b0 + f1 * b1 + f2 * b2
        });
        let [x0, x1, x2] = x;
        let mut d = [zero; N];
        let mut slope = zero;
        for ((di, &ri), ci) in d.iter_mut().zip(&r).zip(&self.c).take(used) {
            let [c0, c1, c2] = *ci;
            *di = Wide::select(c0.ne(zero), -(ri - (c0 * x0 + c1 * x1 + c2 * x2)), zero);
            slope = slope + *di * ri;
        }
        let curvature = self.bends(normals, &d, used);
        let one = Wide::splat(1.0);
        let least = |a: Wide, b: Wide| Wide::select(a.gt(b), b, a);
        // Taken where the step genuinely lowers the energy (above f64 roundoff, |r − C x| > 1e-10 m/s) and the line
        // is bounded by a load reaching zero. Without a floor on −slope, 1e-16 roundoff on a flat 4-corner face drives
        // two diagonally opposite corners to zero load.
        let descends = self.on.and(Wide::splat(-1e-20).gt(slope));
        let mut alpha = Wide::select(
            curvature.gt(zero),
            (-slope).over(Wide::select(curvature.gt(zero), curvature, one)),
            Wide::splat(f64::INFINITY),
        );
        let mut bounded = Mask::default();
        for (q, &di) in points.iter().zip(&d).take(used) {
            let pulls = zero.gt(di);
            bounded = bounded.or(pulls);
            let [load, ..] = q.lambda;
            alpha = least(alpha, Wide::select(pulls, load.max(zero).over(Wide::select(pulls, -di, one)), alpha));
        }
        let take = descends.and(bounded.or(curvature.gt(zero)));
        let alpha = Wide::select(take, alpha, zero);
        for ((q, n), &di) in points.iter_mut().zip(normals).zip(&d).take(used) {
            let [load, t1, t2] = q.lambda;
            let new = (load + alpha * di).max(zero);
            e.push(n, new - load);
            q.lambda = [new, t1, t2];
        }
    }

    /// Takes the coarse step on the bundle's normal rows (`normals`, at the points' separations `separations`), for a
    /// substep `h`, in the biased pass or the relaxing one (`bias`), with the drift folded in by `fold`, the contacts'
    /// softness `soft` and the pass's impulse scale `is`.
    /// In the biased pass a lane with a point across a gap takes none: that point is rigid where the others push
    /// softly, and the space is built for one mode; the sweep after takes it.
    #[inline(always)]
    pub(super) fn apply(
        &self,
        e: &mut Ends,
        (points, normals): (&mut [Point; N], &[Row; N]),
        (has, separations): (&[Mask; N], &[Wide; N]),
        used: usize,
        (h, bias, fold, soft, is): (f64, bool, Wide, Soft, Wide),
    ) {
        let (mut residual, mut lambda) = ([Wide::ZERO; N], [Wide::ZERO; N]);
        let mut gaps = Mask::default();
        for (((q, &on), &s), (r, (ri, li))) in points
            .iter()
            .zip(has)
            .zip(separations)
            .zip(normals.iter().zip(residual.iter_mut().zip(&mut lambda)))
            .take(used)
        {
            let live = on.and(q.mass.ne(Wide::ZERO));
            let (bias_v, mass_scale, _) = speculative(s, h, bias, soft);
            let ([lambda_n, ..], [drift_n, ..]) = (q.lambda, q.drift);
            *ri = mass_scale * (e.row_velocity(r) + drift_n * fold + bias_v);
            *li = lambda_n;
            gaps = gaps.or(live.and(s.gt(Wide::splat(1e-12))));
        }
        // In the relaxing pass every row is rigid, a gap's only shifting its target speed, and the space holds the
        // active rows alone (`solve.rs`), so a lane with a gap takes the step there too.
        let one_mode = if bias { gaps.not() } else { Mask::default().not() };
        let stepped = self.step((&lambda, &residual), normals, is, one_mode, used);
        for ((q, r), (&new, &old)) in points.iter_mut().zip(normals).zip(stepped.iter().zip(&lambda)).take(used) {
            e.push(r, new - old);
            let [lambda_n, ..] = &mut q.lambda;
            *lambda_n = new;
        }
    }

    /// The coarse step: each point's normal impulse corrected by `C x`, `x` solving the rows' conditions projected on
    /// the coarse space, for the rows' residuals `r_i = m_s (v_i + b_i)` (`residual`) and the pass's impulse scale
    /// `i_s` (`is`). A lane whose points are not all in the mode the coarse space was built for (some closing a gap
    /// rigidly, some pushing softly) takes none. Returns each point's new impulse: the step is shortened so that no
    /// impulse goes below zero (a point the full step would pull is left to the sweep).
    #[inline(always)]
    fn step(
        &self,
        (lambda, residual): (&[Wide; N], &[Wide; N]),
        normals: &[Row; N],
        is: Wide,
        one_mode: Mask,
        used: usize,
    ) -> [Wide; N] {
        let zero = Wide::ZERO;
        // Cᵀ (r + i_s D λ).
        let mut rhs = [zero; 3];
        for (i, ci) in self.c.iter().enumerate().take(used) {
            let kii = self.kd.get(i).copied().unwrap_or(zero);
            let ri = residual.get(i).copied().unwrap_or(zero) + is * kii * lambda.get(i).copied().unwrap_or(zero);
            for (slot, &cia) in rhs.iter_mut().zip(ci) {
                *slot = *slot + cia * ri;
            }
        }
        let [b0, b1, b2] = rhs;
        let x: [Wide; 3] = core::array::from_fn(|a| {
            let [g0, g1, g2] = self.g.get(a).copied().unwrap_or([zero; 3]);
            -(g0 * b0 + g1 * b1 + g2 * b2)
        });
        let [x0, x1, x2] = x;
        // The step's direction on each point, `δ = C x`.
        let take = self.on.and(one_mode);
        let delta: [Wide; N] = core::array::from_fn(|i| {
            let [c0, c1, c2] = self.c.get(i).copied().unwrap_or([zero; 3]);
            Wide::select(take.and(c0.ne(zero)), c0 * x0 + c1 * x1 + c2 * x2, zero)
        });
        // How far along it: the energy's own minimiser on the line, `α* = −xᵀ Cᵀ r / xᵀ (Cᵀ K C) x` (1 in exact
        // arithmetic; found again so that a nearly singular `Cᵀ K C`, as two points a few microns apart make, cannot
        // overshoot it), and no farther than keeps every impulse at or above zero. Along the line the energy falls
        // all the way to `α*`, so the step never raises it: a monotone coarse correction (Mandel, "A multilevel
        // iterative method for symmetric, positive definite linear complementarity problems", *Appl. Math. Optim.*
        // 11, 1984; Kornhuber, "Monotone multigrid methods for elliptic variational inequalities I", *Numer. Math.*
        // 69, 1994). Clamping each point at zero after a full step was not: two coincident points' tilt, a mode
        // that costs nearly nothing, put +37 N s on one and −37 on the other, and the clamp left the 37 (#85).
        // The curvature `δᵀ (m_s K + i_s D) δ`, its `K` part read from the impulse the step sums to, `|Jᵀ δ|²` in the
        // bodies' inverse masses (the linear impulse `Σ δ_i` and each side's moment `Σ δ_i (r_i × n)`): a square,
        // accurate where the direction is nearly free. Read as `xᵀ (Cᵀ K C) x`, entries of about 1 cancelled to 1e-16
        // on two points 21 nm apart, and a step of ∓2.2 N s raised the energy by three quarters (the round 16 review,
        // finding 10).
        let mut own = zero;
        for (&d, &kii) in delta.iter().zip(&self.kd).take(used) {
            own = own + kii * d * d;
        }
        let curvature = self.ms * self.bends(normals, &delta, used) + is * own;
        let slope = x0 * b0 + x1 * b1 + x2 * b2;
        let one = Wide::splat(1.0);
        // The lesser of two lanes, as a select (both are finite and at least zero here).
        let least = |a: Wide, b: Wide| Wide::select(a.gt(b), b, a);
        let descends = curvature.gt(zero).and(zero.gt(slope));
        let mut alpha = Wide::select(descends, least((-slope).over(Wide::select(descends, curvature, one)), one), zero);
        for (&l, &d) in lambda.iter().zip(&delta).take(used) {
            let pulls = zero.gt(d);
            alpha = least(alpha, Wide::select(pulls, l.max(zero).over(Wide::select(pulls, -d, one)), one));
        }
        core::array::from_fn(|i| {
            let l = lambda.get(i).copied().unwrap_or(zero);
            let d = delta.get(i).copied().unwrap_or(zero);
            Wide::select(take.and(d.ne(zero)), (l + alpha * d).max(zero), l)
        })
    }
}

#[cfg(test)]
mod tests;
