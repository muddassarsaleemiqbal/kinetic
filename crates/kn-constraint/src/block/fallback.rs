//! What a block's active set answers when it does not settle (`active_set`): the tried answer with the least of the
//! problem's own objective, taken further down it by projected Gauss-Seidel.
//!
//! A block's rows ask for `w = base + M x = 0` on each free row and an impulse pushing outward at each bound, `x`
//! within its bounds: the optimality conditions of the convex problem `min f(x) = ½ xᵀ M x + baseᵀ x` over that box,
//! `M` symmetric and positive semidefinite (Cottle, Pang and Stone, *The Linear Complementarity Problem*, Academic
//! Press 1992, §1.2). For rows on bodies, `M = J M⁻¹ Jᵀ` and `base` the rows' rates less their targets, `f` is, up to a
//! constant, the kinetic energy the impulses leave the bodies with less the work the impulses do at the rows' target
//! rates (`½ |u + M⁻¹ Jᵀ Δ|² − targetᵀ Δ`, `Δ` the change in the impulses): the lower `f`, the less motion is left that
//! the rows did not ask for. The solution's `w` is unique however the rows repeat one another; its `x` need not be.
//!
//! On rows that repeat one another the active set can cycle among answers of the same `w`, or through worse ones. T2's
//! old vehicle rig (issue #126, decisions §265) held its body by two wheels' sideways grip rows on each axle line, the
//! same row twice, at their caps, with a velocity row and a heading row capped at `1e8` across them: the set cycled
//! through twelve working sets, one with the heading row at its cap, and was cut off there, so the biased pass gave the
//! body that row's whole `4.2e5` N·m·s for its positions and the relaxing pass took it back: the body turned 26° to 29°
//! in one step with under 0.3 rad/s of rotation before or after. A body on a line held by two dry-friction rows and a
//! drive capped at `1e8` N, all along it, moved up to 0.11 m more in a step than its velocity carried it, and was left
//! at 105 m/s against the drive's 0.1 m/s. An answer that does not settle is now the tried answer with the least `f`,
//! the warm start among them, swept by projected Gauss-Seidel: each row in turn moved to the least `f` along it within
//! its bounds, which never raises `f` (Cottle, Pang and Stone, §5.2, projected SOR at `ω = 1`). So it leaves no more
//! unasked motion than the impulses the block started from, and on that rig every unsettled solve ended at the
//! problem's minimum, its rows met to 6e-12 m/s (decisions §304).

use super::Terms;
use crate::dense::at;

/// The most projected Gauss-Seidel sweeps over an unsettled block.
const SWEEPS: usize = 64;

/// A sweep that moves no impulse by more than this fraction of the block's largest settles it.
const SETTLED: f64 = 1e-12;

/// The block's objective `f(x) = ½ xᵀ M x + baseᵀ x` (see the module's documentation).
fn objective(m: &[f64], base: &[f64], x: &[f64], n: usize) -> f64 {
    (0..n)
        .map(|i| {
            let mx: f64 = (0..n).map(|k| at(m, n, i, k) * x.get(k).copied().unwrap_or(0.0)).sum();
            x.get(i).copied().unwrap_or(0.0) * (base.get(i).copied().unwrap_or(0.0) + 0.5 * mx)
        })
        .sum()
}

/// `x` within its rows' bounds.
pub(super) fn clamped(x: &[f64], terms: &[Terms]) -> Vec<f64> {
    x.iter().zip(terms).map(|(&xi, t)| kn_math::det::clamp(xi, t.lo, t.hi)).collect()
}

/// The answers the active set tried, each within its bounds, the warm start first: weighed by `f` only if it does not
/// settle, so a block that settles pays for none of it but the copies.
pub(super) struct Tried {
    answers: Vec<Vec<f64>>,
}

impl Tried {
    /// Starting from `start`.
    pub(super) fn new(terms: &[Terms], start: &[f64]) -> Self {
        Self { answers: vec![clamped(start, terms)] }
    }

    /// Keeps `x`, within its bounds.
    pub(super) fn offer(&mut self, terms: &[Terms], x: &[f64]) {
        self.answers.push(clamped(x, terms));
    }

    /// The tried answer with the least `f` (the earliest of equals; one whose `f` is not a number, never over one whose
    /// is), swept by projected Gauss-Seidel until it settles or `SWEEPS` have run.
    pub(super) fn best(self, m: &[f64], base: &[f64], terms: &[Terms], n: usize) -> Vec<f64> {
        let mut least: Option<(f64, Vec<f64>)> = None;
        for x in self.answers {
            let f = objective(m, base, &x, n);
            if least.as_ref().is_none_or(|(g, _)| f < *g || (g.is_nan() && !f.is_nan())) {
                least = Some((f, x));
            }
        }
        let x = least.map_or_else(|| vec![0.0; n], |(_, x)| x);
        descend(m, base, terms, x, n)
    }
}

/// `x` swept by projected Gauss-Seidel, each row in turn moved to the least `f` along it within its bounds, until a
/// sweep moves no impulse by more than `SETTLED` of the largest or `SWEEPS` have run.
fn descend(m: &[f64], base: &[f64], terms: &[Terms], mut x: Vec<f64>, n: usize) -> Vec<f64> {
    for _ in 0..SWEEPS {
        let (mut moved, mut size) = (0.0_f64, 0.0_f64);
        for i in 0..n {
            let (Some(t), Some(xi)) = (terms.get(i), x.get(i).copied()) else { continue };
            let d = at(m, n, i, i);
            if d <= 0.0 {
                continue;
            }
            let w = base.get(i).copied().unwrap_or(0.0)
                + (0..n).map(|k| at(m, n, i, k) * x.get(k).copied().unwrap_or(0.0)).sum::<f64>();
            let new = kn_math::det::clamp(xi - w / d, t.lo, t.hi);
            if !new.is_finite() {
                continue;
            }
            moved = kn_math::det::max(moved, (new - xi).abs());
            size = kn_math::det::max(size, new.abs());
            if let Some(slot) = x.get_mut(i) {
                *slot = new;
            }
        }
        if moved <= SETTLED * size {
            break;
        }
    }
    x
}
