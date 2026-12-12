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
use crate::lone::bundle::{MAX_POINTS, Point};
use crate::lone::wide::{Mask, Wide, part};
use crate::solve::Soft;

/// A mode whose spread is below this share of the largest is one the points cannot tell apart from none.
const FLAT: f64 = 1e-9;

/// A bundle's coarse space for one pass: each point's coordinates in it, the normal rows' block `K`, and the inverse of
/// `Cᵀ K C`, per lane.
pub(super) struct Coarse {
    /// Each point's column entries `C_i = (1, δ_i · p₁, δ_i · p₂)` (zero for a point not present, and for a mode
    /// left out).
    c: [[Wide; 3]; MAX_POINTS],
    /// The normal rows' diagonal `k_ii`.
    kd: [Wide; MAX_POINTS],
    /// `Cᵀ K C` (its modes left out made the identity) and its inverse, row-major.
    gk: [[Wide; 3]; 3],
    g: [[Wide; 3]; 3],
    /// Lanes whose coarse step is taken: a present, moving patch.
    on: Mask,
}

impl Coarse {
    /// The coarse space of `points` (the first `used`, lane `k`'s present where `has[k]`; their normal rows `rows`), for
    /// the summed inverse masses `ims`, and the pass's mass and impulse scales (`m_s`, `i_s`; one mode a
    /// lane, see [`Coarse::step`]).
    #[inline(always)]
    pub(super) fn new(
        (points, rows): (&[Point; MAX_POINTS], &[Row; MAX_POINTS]),
        has: &[Mask; MAX_POINTS],
        used: usize,
        (ims, ms, is): (Wide, Wide, Wide),
    ) -> Self {
        let (one, zero) = (Wide::splat(1.0), Wide::ZERO);
        let flag = |m: Mask| Wide::select(m, one, zero);
        let live = |q: &Point, on: Mask| on.and(q.mass[0].ne(zero));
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
        let mut c = [[zero; 3]; MAX_POINTS];
        for ((q, &on), ci) in points.iter().zip(has).zip(&mut c).take(used) {
            let m = live(q, on);
            let (d1, d2) = (part(&q.ra, 1) - c1, part(&q.ra, 2) - c2);
            *ci = [flag(m), Wide::select(m.and(keep1), d1, zero), Wide::select(m.and(keep2), d2, zero)];
        }
        // The normal rows' block.
        // `(m_s K + i_s D) C` a row at a time, then `Cᵀ` of it: `K`'s entries are found once each.
        let mut kc = [[zero; 3]; MAX_POINTS];
        let mut kd = [zero; MAX_POINTS];
        for (i, (ri, (kci, kdi))) in rows.iter().zip(kc.iter_mut().zip(kd.iter_mut())).enumerate().take(used) {
            for (j, (rj, cj)) in rows.iter().zip(&c).enumerate().take(used) {
                let kij = ims + ri.a.dot(&rj.ia) + ri.b.dot(&rj.ib);
                let w = if i == j {
                    *kdi = kij;
                    (ms + is) * kij
                } else {
                    ms * kij
                };
                for (slot, &cja) in kci.iter_mut().zip(cj) {
                    *slot = *slot + w * cja;
                }
            }
        }
        let mut gk = [[zero; 3]; 3];
        for (a, row) in gk.iter_mut().enumerate() {
            for (b, slot) in row.iter_mut().enumerate() {
                let mut sum = zero;
                for (ci, kci) in c.iter().zip(&kc).take(used) {
                    sum = sum + ci.get(a).copied().unwrap_or(zero) * kci.get(b).copied().unwrap_or(zero);
                }
                *slot = sum;
            }
        }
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
        let [[a, b, cc], [_, d, e], [_, _, f]] = gk;
        let (x11, x12, x13) = (d * f - e * e, cc * e - b * f, b * e - d * cc);
        let (x22, x23, x33) = (a * f - cc * cc, b * cc - a * e, a * d - b * b);
        let det = a * x11 + b * x12 + cc * x13;
        let on = count.gt(zero).and(det.gt(zero));
        let inv = Wide::select(on, one.over(det), zero);
        let g =
            [[x11 * inv, x12 * inv, x13 * inv], [x12 * inv, x22 * inv, x23 * inv], [x13 * inv, x23 * inv, x33 * inv]];
        Self { c, kd, gk, g, on }
    }

    /// Takes the coarse step on the bundle's normal rows (`normals`, at the points' separations `separations`), for a
    /// substep `h`, in the biased pass or the relaxing one (`bias`), with the drift folded in by `fold`, the contacts'
    /// softness `soft` and the pass's impulse scale `is`.
    /// A lane with a point across a gap takes none: the step makes every point an equality, and a point across a gap
    /// is an inequality (it may close the gap, no more); the sweep after takes it.
    #[inline(always)]
    pub(super) fn apply(
        &self,
        e: &mut Ends,
        (points, normals): (&mut [Point; MAX_POINTS], &[Row; MAX_POINTS]),
        (has, separations): (&[Mask; MAX_POINTS], &[Wide; MAX_POINTS]),
        used: usize,
        (h, bias, fold, soft, is): (f64, bool, Wide, Soft, Wide),
    ) {
        let (mut residual, mut lambda) = ([Wide::ZERO; MAX_POINTS], [Wide::ZERO; MAX_POINTS]);
        let mut gaps = Mask::default();
        for (((q, &on), &s), (r, (ri, li))) in points
            .iter()
            .zip(has)
            .zip(separations)
            .zip(normals.iter().zip(residual.iter_mut().zip(&mut lambda)))
            .take(used)
        {
            let live = on.and(q.mass[0].ne(Wide::ZERO));
            let (bias_v, mass_scale, _) = speculative(s, h, bias, soft);
            *ri = mass_scale * (e.row_velocity(r) + q.drift[0] * fold + bias_v);
            *li = q.lambda[0];
            gaps = gaps.or(live.and(s.gt(Wide::ZERO)));
        }
        let stepped = self.step(&lambda, &residual, is, gaps.not(), used);
        for ((q, r), (&new, &old)) in points.iter_mut().zip(normals).zip(stepped.iter().zip(&lambda)).take(used) {
            e.push(r, new - old);
            q.lambda[0] = new;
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
        lambda: &[Wide; MAX_POINTS],
        residual: &[Wide; MAX_POINTS],
        is: Wide,
        one_mode: Mask,
        used: usize,
    ) -> [Wide; MAX_POINTS] {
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
        let delta: [Wide; MAX_POINTS] = core::array::from_fn(|i| {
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
        let [k0, k1, k2] = core::array::from_fn(|a| {
            let [g0, g1, g2] = self.gk.get(a).copied().unwrap_or([zero; 3]);
            g0 * x0 + g1 * x1 + g2 * x2
        });
        let curvature = x0 * k0 + x1 * k1 + x2 * k2;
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
