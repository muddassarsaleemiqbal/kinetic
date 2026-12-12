//! A block of one row solved as a scalar (spike `train`'s next piece, decisions §34): scene I's sixteen hydraulic rigs
//! form 640 such blocks a step, each a cylinder's seal friction or stop alone, and the dense path paid for each the
//! vectors of an active-set solve and an `L D Lᵀ` factor of one entry. Here the same steps, in the same order of
//! operations, on numbers: the same answer to the bit ([`active_set`]'s test).

use super::{MAX_CHANGES, State, Terms};
use crate::dense::DEPENDENT;

/// [`super::active_set`] for one row: its matrix `m` (regularised), `base`, terms, its diagonal with its bodies free
/// (`alone`) and its impulse so far (`start`).
pub(super) fn active_set_one(m: f64, base: f64, t: Terms, alone: f64, start: f64) -> f64 {
    let mut state = if t.lo == t.hi {
        State::Bound(t.lo)
    } else if t.hi.is_finite() && start >= t.hi {
        State::Bound(t.hi)
    } else if start > t.lo || t.lo == f64::NEG_INFINITY {
        State::Free
    } else {
        State::Bound(t.lo)
    };
    let mut x = start;
    for _ in 0..MAX_CHANGES {
        if let State::Bound(b) = state {
            x = b;
        }
        if state == State::Free {
            // No row is held, so the held rows' sum is empty.
            match solve_one(m, -(base + empty()), alone) {
                Some(v) => x = v,
                None => break,
            }
        }
        let mut changed = false;
        if state == State::Free && (x < t.lo || x > t.hi) {
            state = State::Bound(if x < t.lo { t.lo } else { t.hi });
            changed = true;
        }
        if !changed
            && let State::Bound(b) = state
            && t.lo != t.hi
        {
            let w = base + once(m * x);
            if (b == t.lo && w < 0.0) || (b == t.hi && w > 0.0) {
                state = State::Free;
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    kn_math::det::clamp(x, t.lo, t.hi)
}

/// `m x = rhs` for one row as `dense::solve_symmetric` solves it: `None` if `m` is not finite, zero if its pivot is
/// below rounding or [`DEPENDENT`] of `alone` (the row dropped, its least answer), else `rhs / m`.
fn solve_one(m: f64, rhs: f64, alone: f64) -> Option<f64> {
    if !m.is_finite() {
        return None;
    }
    let tiny = kn_math::det::max(m.abs() * 1e-12, f64::MIN_POSITIVE * 1e10);
    if m < tiny || m < DEPENDENT * alone {
        return Some(0.0);
    }
    // The factor's substitutions: forward and back over no other row, each an empty sum.
    let mut x = rhs;
    x -= empty();
    x /= m;
    x -= empty();
    Some(x)
}

/// A sum of no terms, as the dense path's iterator sums take it.
pub(super) fn empty() -> f64 {
    core::iter::empty::<f64>().sum()
}

/// A sum of one term, as the dense path's iterator sums take it.
pub(super) fn once(v: f64) -> f64 {
    core::iter::once(v).sum()
}

#[cfg(test)]
mod tests;
