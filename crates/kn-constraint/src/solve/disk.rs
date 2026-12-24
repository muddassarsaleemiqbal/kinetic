//! A contact point's two friction rows solved as one block on the Coulomb disk.
//!
//! Friction is a force in the tangent plane no longer than `μ` times the normal's, in any direction (Coulomb's law
//! is isotropic). The two rows' impulses `λ` change the point's two slip velocities by `K Δλ`, where `K = J M⁻¹ Jᵀ`
//! is the rows' 2 × 2 effective inverse mass, cross term included. Sticking, the slip is removed exactly:
//! `Δλ = −K⁻¹ v`. Sliding, the impulse is the point of the disk closest to that answer in `K`'s own metric, the one
//! the kinetic energy measures, so the step is the exact minimiser of the energy over the disk (the frictional
//! contact problem as a convex projection: Moreau, "Unilateral contact and dry friction in finite freedom dynamics",
//! 1988; Anitescu and Potra, *Nonlinear Dynamics* 14, 1997). It adds no energy when the impulse it starts from lies
//! on the disk; when the normal has shrunk the disk below it since, bringing it back onto the disk can (`K = I`, an
//! impulse of (2, 0) at no slip and a radius of 1: +0.5), as any clamp of a projected Gauss-Seidel sweep does (the
//! round 13 review, nit 14). A direction the joints block
//! (an eigenvalue of `K` below [`super::BLOCKED`] of the larger) moves nothing and is left out.
//!
//! Two clamps, one a direction, let friction reach `√2 μ N` on a diagonal; one mass for both rows, the smaller,
//! under-relaxed the stiffer by their ratio a sweep, and paired with a blocked row of no mass froze both (the round
//! 12 review, finding 4).

use super::{BLOCKED, Part, Row, Side, row_trees, sources};
use kn_articulation::Source;

/// Newton steps at most for the sliding point's multiplier: quadratic from a start that never overshoots.
const MULTIPLIER_STEPS: usize = 60;

/// The least radius of a disk that friction is found on, N s: below it, its square, and those of the impulses on it, are no
/// longer numbers with sixteen places, and near 1e-162 are zero. Friction that dies away under a normal that does, by the same
/// share each substep, came there in 124 steps, and what put it back on its circle was zero over zero (a rod laid
/// on the ground, decisions §1229).
const LEAST: f64 = 1e-140;

impl Part<'_> {
    /// `J_a M⁻¹ J_bᵀ`: row `a`'s velocity for a unit impulse along row `b`, two rows of one contact point, on the
    /// same sides.
    pub(super) fn cross_response(&mut self, a: &Row, b: &Row) -> f64 {
        if matches!(b.fast, [Some(_), _]) {
            return a
                .sides
                .iter()
                .map(|s| match *s {
                    Side::Body { tree, j, .. } => {
                        b.fast.iter().flatten().find(|f| f.0 == tree).map_or(0.0, |f| f.1.dot(j))
                    }
                    _ => 0.0,
                })
                .sum();
        }
        if let (Some((ta, la, ja)), Some((tb, lb, jb))) = (self.single_link(a), self.single_link(b))
            && (ta, la) == (tb, lb)
        {
            return self.trees.get(ta).map_or(0.0, |t| ja.dot(t.omega_mul(la, jb)));
        }
        let mut k = 0.0;
        for tree in row_trees(b).into_iter().flatten() {
            let (sources, n) = sources(&b.sides, tree, 1.0);
            let Some(t) = self.trees.get_mut(tree) else { continue };
            let src = sources.get(..n).unwrap_or(&[]);
            let mut span = core::mem::take(&mut t.path);
            t.span(
                src.iter().map(|s| match *s {
                    Source::Link(i, _) | Source::Joint(i, _) => i,
                }),
                &mut span,
            );
            t.respond(&span, src);
            t.path = span;
            for s in &a.sides {
                k += match *s {
                    Side::Body { tree: tt, link, j, .. } if tt == tree => {
                        t.links.get(link).map_or(0.0, |l| l.dyn_.dv.dot(j))
                    }
                    Side::Dof { tree: tt, link, j } if tt == tree => {
                        t.links.get(link).map_or(0.0, |l| l.dyn_.dqd.dot(j))
                    }
                    _ => 0.0,
                };
            }
        }
        k
    }
}

/// A point's two friction impulses `lambda`, updated together for their rows' velocities `v` with the rows' effective
/// inverse mass `[k₁₁, k₁₂, k₂₂]`, onto the disk of radius `limit`.
pub(crate) fn disk_block(lambda: [f64; 2], v: [f64; 2], k: [f64; 3], limit: f64) -> (f64, f64) {
    if limit <= LEAST {
        return (0.0, 0.0);
    }
    let ([k11, k12, k22], [lambda1, lambda2], [v1, v2]) = (k, lambda, v);
    // K's eigenvectors (columns of a rotation) and eigenvalues, the larger first.
    let half = 0.5 * (k11 - k22);
    let d = kn_math::det::sqrt(half * half + k12 * k12);
    let mid = 0.5 * (k11 + k22);
    let (l1, l2) = (mid + d, mid - d);
    if l1 <= 0.0 {
        return (lambda1, lambda2);
    }
    // The first eigenvector, from whichever of K − l₁ I's rows is the better conditioned. `l₁ − k₂₂ = half + d` and
    // `l₁ − k₁₁ = d − half`, each a sum of two terms of one sign: formed as differences they cancelled to zero for a
    // `K` isotropic but for rounding (diagonals 2e-17 apart), and the eigenvector was 0 / 0 (round 14).
    let (ex, ey) = if d == 0.0 {
        (1.0, 0.0)
    } else if half >= 0.0 {
        let n = kn_math::det::sqrt((half + d) * (half + d) + k12 * k12);
        ((half + d) / n, k12 / n)
    } else {
        let n = kn_math::det::sqrt(k12 * k12 + (d - half) * (d - half));
        (k12 / n, (d - half) / n)
    };
    let to = |x: f64, y: f64| (ex * x + ey * y, -ey * x + ex * y);
    let back = |p: f64, q: f64| (ex * p - ey * q, ey * p + ex * q);
    let (lp, lq) = to(lambda1, lambda2);
    let (vp, vq) = to(v1, v2);
    // K's eigenvalues, a blocked second one as zero.
    let (k1, k2) = (l1, if l2 > BLOCKED * l1 { l2 } else { 0.0 });

    // Sticking: each direction that moves anything stops; one that moves nothing keeps its impulse.
    let (tp, tq) = (lp - vp / l1, if k2 > 0.0 { lq - vq / k2 } else { lq });
    if tp * tp + tq * tq <= limit * limit {
        return back(tp, tq);
    }
    // Sliding: the disk's point nearest the target in K's metric, `x_i = k_i t_i / (k_i + μ)` with `μ ≥ 0` putting it
    // on the circle. A direction that moves nothing goes to zero for any `μ > 0`; if the moving one alone fits, it
    // keeps its target and the other takes what is left of the disk.
    if k2 == 0.0 && tp.abs() <= limit {
        let room = kn_math::det::sqrt(limit * limit - tp * tp);
        return back(tp, tq.signum() * room.min(tq.abs()));
    }
    let size = |mu: f64| {
        // A blocked direction's share is zero (and 0 / 0 at `μ = 0`).
        let (x, y) = (k1 * tp / (k1 + mu), if k2 > 0.0 { k2 * tq / (k2 + mu) } else { 0.0 });
        (x, y, x * x + y * y)
    };
    // Newton on `1/|x(μ)| − 1/r`, which is concave and increasing in `μ` (the secular equation of a trust region;
    // Moré and Sorensen, *SIAM J. Sci. Stat. Comput.* 4(3), 1983): from `μ = 0` its steps never pass the root.
    let mut mu = 0.0;
    for _ in 0..MULTIPLIER_STEPS {
        let (x, y, s) = size(mu);
        let norm = kn_math::det::sqrt(s);
        let f = 1.0 / norm - 1.0 / limit;
        if f.abs() <= 1e-15 / limit {
            break;
        }
        // d|x|/dμ = −Σ x_i² / (k_i + μ) / |x|.
        let ds = -(x * x / (k1 + mu) + if k2 > 0.0 { y * y / (k2 + mu) } else { 0.0 }) / norm;
        let df = -ds / s;
        if df.is_nan() || df <= 0.0 {
            break;
        }
        mu = kn_math::det::max(mu - f / df, 0.0);
    }
    let (x, y, s) = size(mu);
    // The circle exactly, against the multiplier's last rounding.
    let scale = limit / kn_math::det::sqrt(s);
    back(x * scale, y * scale)
}

#[cfg(test)]
mod tests;
