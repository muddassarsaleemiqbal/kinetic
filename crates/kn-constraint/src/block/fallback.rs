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

/// An answer `x` within its bounds, and what it leaves each row, `w = base + M x`, kept with it: a row that moves costs its
/// column alone, and `f(x) = ½ xᵀ (base + w)` a row's length. Found from `M` anew each time, a round over 121 rows of which
/// four moved cost sixteen thousand products some ten times over (decisions §1440).
pub(super) struct Stand<'a> {
    m: &'a [f64],
    base: &'a [f64],
    terms: &'a [Terms],
    alone: &'a [f64],
    pub(super) x: Vec<f64>,
    w: Vec<f64>,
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

    /// The tried answer with the least `f`, and that: the earliest of equals; one whose `f` is not a number, never over one whose is.
    pub(super) fn least<'a>(
        self,
        (m, base): (&'a [f64], &'a [f64]),
        (terms, alone): (&'a [Terms], &'a [f64]),
    ) -> Option<(f64, Stand<'a>)> {
        let mut least: Option<(f64, Stand<'_>)> = None;
        for x in self.answers {
            let stand = Stand::new((m, base), (terms, alone), x);
            let f = stand.objective();
            if least.as_ref().is_none_or(|(g, _)| f < *g || (g.is_nan() && !f.is_nan())) {
                least = Some((f, stand));
            }
        }
        least
    }

    /// Its least taken down `f` by rounds of sweeps and subspace steps until it settles or `ROUNDS` have run (`alone`: each
    /// row's diagonal with its bodies free, for finding dependent rows).
    pub(super) fn best(self, problem: (&[f64], &[f64]), rows: (&[Terms], &[f64]), n: usize) -> Vec<f64> {
        let Some((mut f, mut stand)) = self.least(problem, rows) else { return vec![0.0; n] };
        for _ in 0..ROUNDS {
            let start = stand.x.clone();
            for _ in 0..SWEEPS {
                stand.sweep();
            }
            stand.subspace();
            stand.read();
            let size = stand.x.iter().fold(0.0, |s, v| kn_math::det::max(s, v.abs()));
            let moved = stand.x.iter().zip(&start).fold(0.0, |s, (a, b)| kn_math::det::max(s, (a - b).abs()));
            let now = stand.objective();
            if moved <= SETTLED * size || f - now <= FLAT * now.abs() {
                break;
            }
            f = now;
        }
        stand.x
    }
}

impl<'a> Stand<'a> {
    fn new((m, base): (&'a [f64], &'a [f64]), (terms, alone): (&'a [Terms], &'a [f64]), x: Vec<f64>) -> Self {
        let mut out = Self { m, base, terms, alone, x, w: Vec::new() };
        out.read();
        out
    }

    /// Row `i` of `M`, its column too.
    fn row(&self, i: usize) -> &'a [f64] {
        let n = self.base.len();
        self.m.get(i * n..(i + 1) * n).unwrap_or(&[])
    }

    /// Reads `w` anew from `x`.
    fn read(&mut self) {
        self.w = (0..self.base.len())
            .map(|i| {
                let mx: f64 = self.row(i).iter().zip(&self.x).map(|(a, x)| a * x).sum();
                self.base.get(i).copied().unwrap_or(0.0) + mx
            })
            .collect();
    }

    /// The block's objective `f(x) = ½ xᵀ M x + baseᵀ x` (see the module's documentation).
    fn objective(&self) -> f64 {
        self.x.iter().zip(self.base.iter().zip(&self.w)).map(|(x, (b, w))| 0.5 * x * (b + w)).sum()
    }

    /// Moves the rows by `by`, `(row, how far)`.
    fn push(&mut self, by: &[(usize, f64)]) {
        for &(i, d) in by {
            if let Some(slot) = self.x.get_mut(i) {
                *slot += d;
            }
            let row = self.row(i);
            for (w, a) in self.w.iter_mut().zip(row) {
                *w += a * d;
            }
        }
    }

    /// One projected Gauss-Seidel sweep of `x`: each row in turn moved to the least `f` along it within its bounds.
    ///
    /// A row that its trees' own joints hold already (a pin's out of the plane of the linkage it closes) moves nothing, its
    /// diagonal rounding: it is passed over, as [`solve_symmetric`] drops it. Moved, its impulse was one rounding over
    /// another: a nested four-bar at rest on five of its stops was given 1e30 N·s across its plane, and flung (decisions
    /// §866).
    fn sweep(&mut self) {
        let (terms, alone) = (self.terms, self.alone);
        for (i, t) in terms.iter().enumerate() {
            let (Some(&xi), Some(&wi)) = (self.x.get(i), self.w.get(i)) else { continue };
            let d = self.row(i).get(i).copied().unwrap_or(0.0);
            if d <= DEPENDENT * kn_math::det::max(alone.get(i).copied().unwrap_or(0.0), 0.0) {
                continue;
            }
            let new = kn_math::det::clamp(xi - wi / d, t.lo, t.hi);
            if new.is_finite() && new != xi {
                self.push(&[(i, new - xi)]);
                // To the bound itself, not to the last digit beside it.
                if let Some(slot) = self.x.get_mut(i) {
                    *slot = new;
                }
            }
        }
    }

    /// Moves `x` toward the least `f` over the rows not held at a bound they push against, solved together, as far as
    /// lowers `f` within the bounds: whole, or cut by halves. Leaves `x` where no part of the step does.
    fn subspace(&mut self) {
        let loose = |((t, xi), wi): ((&Terms, &f64), &f64)| {
            t.lo < t.hi && (*xi > t.lo || *wi < 0.0) && (*xi < t.hi || *wi > 0.0)
        };
        let rows = self.terms.iter().zip(&self.x).zip(&self.w).enumerate();
        let free: Vec<usize> = rows.filter(|(_, r)| loose(*r)).map(|(i, _)| i).collect();
        let (n, f) = (self.base.len(), free.len());
        let mut sub: Vec<f64> =
            free.iter().flat_map(|&i| free.iter().map(move |&k| (i, k))).map(|(i, k)| at(self.m, n, i, k)).collect();
        let mut step: Vec<f64> = free.iter().map(|&i| -self.w.get(i).copied().unwrap_or(0.0)).collect();
        let reference: Vec<f64> = free.iter().map(|&i| self.alone.get(i).copied().unwrap_or(0.0)).collect();
        if f == 0 || !solve_symmetric(&mut sub, &mut step, &reference, f) {
            return;
        }
        let mut share = 1.0;
        for _ in 0..HALVINGS {
            let by: Vec<(usize, f64)> = free
                .iter()
                .zip(&step)
                .filter_map(|(&i, d)| {
                    let (t, x) = (self.terms.get(i)?, *self.x.get(i)?);
                    let went = kn_math::det::clamp(x + share * d, t.lo, t.hi) - x;
                    (went != 0.0).then_some((i, went))
                })
                .collect();
            if self.lowers(&by) {
                self.push(&by);
                for &(i, _) in &by {
                    if let (Some(slot), Some(t)) = (self.x.get_mut(i), self.terms.get(i)) {
                        *slot = kn_math::det::clamp(*slot, t.lo, t.hi);
                    }
                }
                return;
            }
            share *= 0.5;
        }
    }

    /// Whether the move `by` lowers `f`: `wᵀ δ + ½ δᵀ M δ`.
    fn lowers(&self, by: &[(usize, f64)]) -> bool {
        let sum: f64 = by
            .iter()
            .map(|&(i, d)| {
                let row = self.row(i);
                let md: f64 = by.iter().map(|&(k, e)| row.get(k).copied().unwrap_or(0.0) * e).sum();
                d * (self.w.get(i).copied().unwrap_or(0.0) + 0.5 * md)
            })
            .sum();
        sum < 0.0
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
