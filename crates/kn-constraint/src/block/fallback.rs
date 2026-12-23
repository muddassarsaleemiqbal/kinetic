//! What a block's active set answers when it does not settle (`active_set`): the tried answer with the least of the
//! problem's own objective, taken down to its minimum by gradient projection and subspace steps.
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
//!
//! A large block is another matter: a crawler's two chains of 49 links on their rollers, teeth and shoes are one block
//! of 280 to 440 one-sided rows, near half of whose solves do not settle, and Gauss-Seidel carries an impulse one link
//! a sweep, so 64 sweeps left it far from the minimum and the machine bounced on its own tracks (decisions §547).
//! So the sweeps only find which rows are at their bounds, and between them the rows that are not are solved together,
//! exactly, and the step to that answer is cut back by halves, within the bounds, until `f` falls: gradient projection
//! with subspace minimisation (Moré and Toraldo, "On the solution of large quadratic programming problems with bound
//! constraints", *SIAM Journal on Optimization* 1 (1), 1991, which ends at the minimum in a finite number of steps
//! where no bound is met by accident). Every step lowers `f`, so what holds of the sweeps' answer holds of this one.

use super::Terms;
use crate::dense::{DEPENDENT, at, solve_symmetric};

/// The most rounds of sweeps and a subspace step over an unsettled block.
const ROUNDS: usize = 64;

/// The projected Gauss-Seidel sweeps a round starts with.
const SWEEPS: usize = 2;

/// The most times a subspace step is halved.
const HALVINGS: usize = 12;

/// A round that moves no impulse by more than this fraction of the block's largest settles it.
const SETTLED: f64 = 1e-12;

/// So does one that lowers `f` by no more than this fraction of it. Rows that all but repeat one another leave `f` a
/// valley with a floor all but flat, along which the sweeps creep by the same step every round for as long as they are
/// let: 113 rows of a crawler that turns on its tracks, its boom against its stop, went 64 rounds for 1e-12 of `f` each.
/// What the rounds left out could still take off is under `ROUNDS` times this.
const FLAT: f64 = 1e-11;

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
    /// is), taken down `f` by rounds of sweeps and subspace steps until it settles or `ROUNDS` have run (`alone`: each
    /// row's diagonal with its bodies free, for finding dependent rows).
    pub(super) fn best(self, (m, base): (&[f64], &[f64]), (terms, alone): (&[Terms], &[f64]), n: usize) -> Vec<f64> {
        let mut least: Option<(f64, Vec<f64>)> = None;
        for x in self.answers {
            let f = objective(m, base, &x, n);
            if least.as_ref().is_none_or(|(g, _)| f < *g || (g.is_nan() && !f.is_nan())) {
                least = Some((f, x));
            }
        }
        let (mut f, mut x) = least.unwrap_or_else(|| (0.0, vec![0.0; n]));
        for _ in 0..ROUNDS {
            let start = x.clone();
            for _ in 0..SWEEPS {
                sweep((m, base), (terms, alone), &mut x, n);
            }
            subspace((m, base), (terms, alone), &mut x, n);
            let size = x.iter().fold(0.0, |s, v| kn_math::det::max(s, v.abs()));
            let moved = x.iter().zip(&start).fold(0.0, |s, (a, b)| kn_math::det::max(s, (a - b).abs()));
            let now = objective(m, base, &x, n);
            if moved <= SETTLED * size || f - now <= FLAT * now.abs() {
                break;
            }
            f = now;
        }
        x
    }
}

/// Row `i`'s `w = base + M x`.
fn residual((m, base): (&[f64], &[f64]), x: &[f64], i: usize, n: usize) -> f64 {
    base.get(i).copied().unwrap_or(0.0) + (0..n).map(|k| at(m, n, i, k) * x.get(k).copied().unwrap_or(0.0)).sum::<f64>()
}

/// One projected Gauss-Seidel sweep of `x`: each row in turn moved to the least `f` along it within its bounds.
///
/// A row that its trees' own joints hold already (a pin's out of the plane of the linkage it closes) moves nothing, its
/// diagonal rounding: it is passed over, as [`solve_symmetric`] drops it. Moved, its impulse was one rounding over
/// another: a nested four-bar at rest on five of its stops was given 1e30 N·s across its plane, and flung (decisions
/// §866).
fn sweep((m, base): (&[f64], &[f64]), (terms, alone): (&[Terms], &[f64]), x: &mut [f64], n: usize) {
    for i in 0..n {
        let (Some(t), Some(xi)) = (terms.get(i), x.get(i).copied()) else { continue };
        let d = at(m, n, i, i);
        if d <= DEPENDENT * kn_math::det::max(alone.get(i).copied().unwrap_or(0.0), 0.0) {
            continue;
        }
        let new = kn_math::det::clamp(xi - residual((m, base), x, i, n) / d, t.lo, t.hi);
        if let Some(slot) = x.get_mut(i).filter(|_| new.is_finite()) {
            *slot = new;
        }
    }
}

/// Moves `x` toward the least `f` over the rows not held at a bound they push against, solved together, as far as
/// lowers `f` within the bounds: whole, or cut by halves. Leaves `x` where no part of the step does.
fn subspace((m, base): (&[f64], &[f64]), (terms, alone): (&[Terms], &[f64]), x: &mut Vec<f64>, n: usize) {
    let w: Vec<f64> = (0..n).map(|i| residual((m, base), x, i, n)).collect();
    let loose =
        |((t, xi), wi): ((&Terms, &f64), &f64)| t.lo < t.hi && (*xi > t.lo || *wi < 0.0) && (*xi < t.hi || *wi > 0.0);
    let free: Vec<usize> =
        terms.iter().zip(x.iter()).zip(&w).enumerate().filter(|(_, r)| loose(*r)).map(|(i, _)| i).collect();
    let f = free.len();
    let mut sub: Vec<f64> = free.iter().flat_map(|&i| free.iter().map(move |&k| at(m, n, i, k))).collect();
    let mut step: Vec<f64> = free.iter().map(|&i| -w.get(i).copied().unwrap_or(0.0)).collect();
    let reference: Vec<f64> = free.iter().map(|&i| alone.get(i).copied().unwrap_or(0.0)).collect();
    if f == 0 || !solve_symmetric(&mut sub, &mut step, &reference, f) {
        return;
    }
    let was = objective(m, base, x, n);
    let mut share = 1.0;
    for _ in 0..HALVINGS {
        let mut to = x.clone();
        for (&i, d) in free.iter().zip(&step) {
            if let (Some(slot), Some(t)) = (to.get_mut(i), terms.get(i)) {
                *slot = kn_math::det::clamp(*slot + share * d, t.lo, t.hi);
            }
        }
        if objective(m, base, &to, n) < was {
            *x = to;
            return;
        }
        share *= 0.5;
    }
}

#[cfg(test)]
mod tests {
    use super::{Terms, Tried};

    /// By hand: a row that its trees' joints hold already, its diagonal and its rate rounding, is given no impulse, and the
    /// row beside it what stops it, 2 N·s.
    #[test]
    fn a_row_held_already_is_given_nothing() {
        let free = Terms { r: 0.0, lo: f64::NEG_INFINITY, hi: f64::INFINITY, soft: 0.0 };
        let (m, base) = ([0.5, 1e-17, 1e-17, 1e-33], [-1.0, 1e-16]);
        let x = Tried::new(&[free; 2], &[0.0; 2]).best((&m, &base), (&[free; 2], &[1.0; 2]), 2);
        assert!((x[0] - 2.0).abs() < 1e-12 && x[1].abs() < 1e-9, "{x:?}");
    }
}
