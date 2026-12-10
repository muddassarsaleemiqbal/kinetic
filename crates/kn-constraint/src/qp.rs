//! A small dense convex quadratic program with bounds: `min ½ xᵀ M x + bᵀ x`, `lo ≤ x ≤ hi`, `M` symmetric
//! positive semidefinite, by the primal active-set method (Nocedal & Wright, *Numerical Optimization*, 2nd ed.,
//! algorithm 16.3).
//!
//! It keeps `x` feasible throughout. Each iteration solves for the step that minimises over the free rows with the
//! bound rows held, then moves along it only as far as the first bound in the way, which joins the bound set; when
//! the step is zero, the bound row whose multiplier has the wrong sign (the one pulling hardest inward) is freed. One
//! change at a time, each lowering the objective or leaving it with a smaller working set, so it cannot cycle as
//! jumping to each subproblem's answer and clamping can: that returned a contact at zero impulse still closing at
//! 2.4 m/s for a rope's links over a bar, whose rows are nearly dependent.

use super::dense::{at, solve_symmetric};

/// The most iterations, per row: each adds or frees one bound.
const ITERATIONS_PER_ROW: usize = 4;
/// A step whose largest component is below this (in the impulses' units, N·s) is zero.
const STILL: f64 = 1e-12;

/// The rows' bounds.
#[derive(Clone, Copy, Debug)]
pub(super) struct Bounds {
    pub(super) lo: f64,
    pub(super) hi: f64,
}

/// Solves the program from `start` (clamped into the bounds). With `w = M x + b`, the answer has `w = 0` on rows
/// strictly inside their bounds, `w ≥ 0` at a lower bound and `w ≤ 0` at an upper one.
pub(super) fn box_qp(m: &[f64], b: &[f64], bounds: &[Bounds], start: &[f64], n: usize) -> Vec<f64> {
    let mut x: Vec<f64> =
        (0..n).map(|i| bounds.get(i).map_or(0.0, |t| kn_math::det::clamp(start.get(i).copied().unwrap_or(0.0), t.lo, t.hi))).collect();
    // Rows held at a bound: a fixed row (lo = hi), and a row the start leaves at one.
    let mut held: Vec<bool> = (0..n)
        .map(|i| bounds.get(i).is_some_and(|t| t.lo == t.hi || x.get(i).is_some_and(|&xi| xi == t.lo || xi == t.hi)))
        .collect();
    let gradient = |x: &[f64], i: usize| -> f64 {
        b.get(i).copied().unwrap_or(0.0) + (0..n).map(|k| at(m, n, i, k) * x.get(k).copied().unwrap_or(0.0)).sum::<f64>()
    };
    for _ in 0..ITERATIONS_PER_ROW * n.max(1) {
        let free: Vec<usize> = (0..n).filter(|&i| !held.get(i).copied().unwrap_or(true)).collect();
        let Some(target) = least(m, b, &x, &free, n) else { break };
        let p: Vec<f64> = free.iter().zip(&target).map(|(&i, &t)| t - x.get(i).copied().unwrap_or(0.0)).collect();
        let largest = p.iter().map(|v| v.abs()).fold(0.0, kn_math::det::max);
        if largest <= STILL {
            // At the subproblem's minimum: free the bound row pulling hardest inward, or stop.
            let mut worst: Option<(usize, f64)> = None;
            for i in 0..n {
                let (Some(t), Some(true), Some(&xi)) = (bounds.get(i), held.get(i).copied(), x.get(i)) else { continue };
                if t.lo == t.hi {
                    continue;
                }
                let g = gradient(&x, i);
                // At the lower bound the row must push (w ≥ 0); at the upper, w ≤ 0.
                let pull = if xi == t.lo { -g } else { g };
                if pull > 0.0 && worst.is_none_or(|(_, w)| pull > w) {
                    worst = Some((i, pull));
                }
            }
            match worst {
                Some((i, _)) => {
                    if let Some(slot) = held.get_mut(i) {
                        *slot = false;
                    }
                }
                None => break,
            }
            continue;
        }
        // The longest step along `p` that stays within the bounds, and the row that stops it.
        let mut alpha = 1.0;
        let mut blocking = None;
        for (r, &i) in free.iter().enumerate() {
            let (Some(t), Some(&pi), Some(&xi)) = (bounds.get(i), p.get(r), x.get(i)) else { continue };
            let room = if pi > 0.0 { (t.hi - xi) / pi } else if pi < 0.0 { (t.lo - xi) / pi } else { f64::INFINITY };
            if room < alpha {
                alpha = kn_math::det::max(room, 0.0);
                blocking = Some((i, if pi > 0.0 { t.hi } else { t.lo }));
            }
        }
        for (r, &i) in free.iter().enumerate() {
            if let (Some(slot), Some(&pi)) = (x.get_mut(i), p.get(r)) {
                *slot += alpha * pi;
            }
        }
        if let Some((i, bound)) = blocking {
            if let Some(slot) = x.get_mut(i) {
                *slot = bound;
            }
            if let Some(slot) = held.get_mut(i) {
                *slot = true;
            }
        }
    }
    share(m, b, bounds, &mut x, &held, n);
    x
}

/// The least `x` over the rows `free` with the others held where `x` has them: `M_FF x_F = −(b_F + M_FH x_H)`.
fn least(m: &[f64], b: &[f64], x: &[f64], free: &[usize], n: usize) -> Option<Vec<f64>> {
    let f = free.len();
    let mut sub = vec![0.0; f * f];
    let mut rhs = vec![0.0; f];
    for (r, &i) in free.iter().enumerate() {
        let held: f64 = (0..n)
            .filter(|k| free.binary_search(k).is_err())
            .map(|k| at(m, n, i, k) * x.get(k).copied().unwrap_or(0.0))
            .sum();
        if let Some(slot) = rhs.get_mut(r) {
            *slot = -(b.get(i).copied().unwrap_or(0.0) + held);
        }
        for (c, &k) in free.iter().enumerate() {
            if let Some(slot) = sub.get_mut(r * f + c) {
                *slot = at(m, n, i, k);
            }
        }
    }
    (f == 0 || solve_symmetric(&mut sub, &mut rhs, f)).then_some(rhs)
}

/// Frees the bound rows whose multipliers are zero and takes the least answer with them, if it stays within the
/// bounds: two contacts on one point, or slings in a self-stress, then share their load instead of one taking it
/// all, as the joint rows' blocks do (`dense.rs`).
fn share(m: &[f64], b: &[f64], bounds: &[Bounds], x: &mut [f64], held: &[bool], n: usize) {
    let scale = b.iter().map(|v| v.abs()).fold(0.0, kn_math::det::max);
    let tol = 1e-9 * (1.0 + scale);
    let free: Vec<usize> = (0..n)
        .filter(|&i| {
            let (Some(t), Some(&h)) = (bounds.get(i), held.get(i)) else { return false };
            if !h {
                return true;
            }
            let g = b.get(i).copied().unwrap_or(0.0)
                + (0..n).map(|k| at(m, n, i, k) * x.get(k).copied().unwrap_or(0.0)).sum::<f64>();
            t.lo < t.hi && g.abs() <= tol
        })
        .collect();
    if free.iter().all(|&i| !held.get(i).copied().unwrap_or(false)) {
        return;
    }
    let Some(target) = least(m, b, x, &free, n) else { return };
    let inside = free.iter().zip(&target).all(|(&i, &t)| bounds.get(i).is_some_and(|bd| t >= bd.lo && t <= bd.hi));
    if inside {
        for (&i, &t) in free.iter().zip(&target) {
            if let Some(slot) = x.get_mut(i) {
                *slot = t;
            }
        }
    }
}

#[cfg(test)]
mod tests;
