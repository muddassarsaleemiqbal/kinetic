//! The active set of one block's solve: which rows push and which stand at a bound (Nocedal and Wright, *Numerical
//! Optimization*, 2nd ed., section 16.5; the module above).

use super::kept::Kept;
use super::{Terms, fallback, sparse};

/// The most active-set changes per solve; a solve that has not settled by then takes the best answer it tried, taken
/// down to the least of the problem's objective (`fallback.rs`).
const MAX_CHANGES: usize = 32;

/// The most changes in a row that turn over no fewer rows than the fewest so far did, before the same: a set on its way to
/// its answer turns over fewer and fewer, one that goes round does not (Júdice and Pires, "A block principal pivoting algorithm for
/// large-scale strictly monotone linear complementarity problems", *Computers & Operations Research* 21 (5), 1994, whose method
/// takes to its safe steps so).
const PATIENCE: usize = 3;

/// Two rows all but repeat one another where the square of the cosine between them, in the bodies' inverse mass, is over
/// this.
const REPEATS: f64 = 1.0 - 1e-4;

/// Where a row stands in the active set.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum State {
    Free,
    /// Held at a bound (0 for a limit, `±max` for dry friction).
    Bound(f64),
}

/// Where a row stood in the last answer that settled, whatever its bounds then were.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Stood {
    Free,
    Lower,
    Upper,
    /// Its two bounds were one.
    Fixed,
}

impl Stood {
    fn of(state: State, t: &Terms) -> Self {
        match state {
            State::Free => Self::Free,
            State::Bound(_) if t.lo == t.hi => Self::Fixed,
            State::Bound(b) if b == t.hi => Self::Upper,
            State::Bound(_) => Self::Lower,
        }
    }
}

/// Finds impulses `x` within their bounds with `w = base + M x` zero on free rows and pushing outward at bounds
/// (`alone`: each row's diagonal with its bodies free, for finding dependent rows). One that does not settle within
/// `MAX_CHANGES` (a set of rows that repeat one another can cycle) answers with the tried answer that leaves the least
/// unasked motion, the warm start `start` among them, taken down to the least there is (`fallback.rs`): its last
/// answer could be anything the cycle passed through, a row capped at `1e8` at its cap among them (issue #126).
pub(super) fn active_set(
    m: &[f64],
    base: &[f64],
    (terms, alone): (&[Terms], &[f64]),
    (start, kept): (&[f64], &mut Kept),
    n: usize,
) -> Vec<f64> {
    active_set_of(&sparse::Matrix::of(m, n), base, (terms, alone), (start, kept), n)
}

/// [`active_set`] on a matrix read as its size asks for.
pub(super) fn active_set_of(
    m: &sparse::Matrix<'_>,
    base: &[f64],
    (terms, alone): (&[Terms], &[f64]),
    (start, kept): (&[f64], &mut Kept),
    n: usize,
) -> Vec<f64> {
    if kn_body::profile::ENABLED {
        kn_body::profile::count("active sets", 1);
    }
    // A set that went round will again: a few rows of a small block that hold the same thing between them. Only where the block is taken down
    // whole after it: `fallback.rs` stops where little is left to gain, short of what a stiff spring's row asks for, and a set that settles
    // is exact.
    let (x, settled, tried) = if kept.round && kept.whole && !m.large() {
        (Vec::new(), false, fallback::Tried::new(terms, start))
    } else {
        pivot(m, base, (terms, alone), (start, kept), n)
    };
    kept.round = !settled;
    if settled {
        return x;
    }
    if kept.whole {
        return tried.least((m.dense(), base), (terms, alone)).map_or_else(|| vec![0.0; n], |(_, stand)| stand.x);
    }
    let x = tried.best((m.dense(), base), (terms, alone), n);
    // The next solve in this substep starts where this one ends.
    let at = |(&x, t): (&f64, &Terms)| if x <= t.lo || x >= t.hi { State::Bound(x) } else { State::Free };
    kept.settled(x.iter().zip(terms).map(|p| Stood::of(at(p), p.1)).collect());
    x
}

/// The active set's changes from `start`: its last answer within the bounds, whether it settled, and the best answer
/// it tried (`fallback.rs`).
fn pivot(
    m: &sparse::Matrix<'_>,
    base: &[f64],
    (terms, alone): (&[Terms], &[f64]),
    (start, kept): (&[f64], &mut Kept),
    n: usize,
) -> (Vec<f64>, bool, fallback::Tried) {
    let mut tried = fallback::Tried::new(terms, start);
    let mut settled = false;
    let mut state = begun(terms, start, kept.stood(n));
    let mut x = start.to_vec();
    // Which rows are free, and at which bound the others are, decides the answer and the changes after it: a set met
    // before is a cycle, which more changes would only go round again.
    let mut met: Vec<Vec<State>> = Vec::new();
    let (mut fewest, mut patience) = (n + 1, PATIENCE);
    for _ in 0..MAX_CHANGES {
        if met.contains(&state) {
            break;
        }
        if let Some(was) = met.last() {
            let turned = was.iter().zip(&state).filter(|(a, b)| a != b).count();
            if turned < fewest {
                (fewest, patience) = (turned, PATIENCE);
            } else if patience > 0 {
                patience -= 1;
            } else {
                break;
            }
        }
        met.push(state.clone());
        if kn_body::profile::ENABLED {
            kn_body::profile::count("blocks: active-set solves", 1);
        }
        let free: Vec<usize> = (0..n).filter(|&i| state.get(i) == Some(&State::Free)).collect();
        for (i, s) in state.iter().enumerate() {
            if let (State::Bound(b), Some(slot)) = (*s, x.get_mut(i)) {
                *slot = b;
            }
        }
        // What the rows at their bounds give the free ones.
        let bound: Vec<f64> = state.iter().zip(&x).map(|(s, &v)| if *s == State::Free { 0.0 } else { v }).collect();
        let held: Vec<(usize, f64)> = bound.iter().copied().enumerate().filter(|(_, v)| *v != 0.0).collect();
        let mut rhs = m.map(free.len(), |m, r| {
            let i = free.get(r).copied().unwrap_or(n);
            -(base.get(i).copied().unwrap_or(0.0) + m.times_held(i, &bound, &held))
        });
        let reference: Vec<f64> = free.iter().map(|&i| alone.get(i).copied().unwrap_or(0.0)).collect();
        if !m.solve_among(&free, &mut rhs, (&reference, kept)) {
            break;
        }
        for (r, &i) in free.iter().enumerate() {
            if let Some(slot) = x.get_mut(i) {
                *slot = rhs.get(r).copied().unwrap_or(0.0);
            }
        }
        m.lean(&free, &mut x, kept);
        tried.offer(terms, &x);
        // A free row the solve left unmet goes to the bound it pushes towards; else a free row past a bound goes to
        // it; else a bound row that pulls inward is freed.
        let pushed = m.products(&x);
        let mut changed = bound_unmet((m, base, &pushed), terms, &free, &mut state);
        if !changed {
            for &i in &free {
                let (Some(t), Some(xi)) = (terms.get(i), x.get(i).copied()) else { continue };
                if xi < t.lo || xi > t.hi {
                    if let Some(s) = state.get_mut(i) {
                        *s = State::Bound(if xi < t.lo { t.lo } else { t.hi });
                    }
                    changed = true;
                }
            }
        }
        if !changed {
            for i in 0..n {
                let (Some(t), Some(State::Bound(b))) = (terms.get(i), state.get(i).copied()) else { continue };
                if t.lo == t.hi {
                    continue;
                }
                let w = base.get(i).copied().unwrap_or(0.0) + pushed.get(i).map_or(0.0, |p| p.0);
                // At the lower bound the row must push (w ≥ 0); at the upper bound, w ≤ 0.
                if (b == t.lo && w < 0.0) || (b == t.hi && w > 0.0) {
                    if let Some(s) = state.get_mut(i) {
                        *s = State::Free;
                    }
                    changed = true;
                }
            }
        }
        if !changed {
            settled = true;
            break;
        }
    }
    if settled {
        kept.settled(state.iter().zip(terms).map(|(&s, t)| Stood::of(s, t)).collect());
    }
    (fallback::clamped(&x, terms), settled, tried)
}

/// The rows' states the active set starts from: where they `stood` when the block last settled in this substep, at the
/// bounds they have now, else as the impulses `start` stand to them.
///
/// The relaxing pass's joint frictions may bear twice what the biased one's may (`Kind::Bounded`), so one that slips stands
/// at half its bound as that pass begins, and by its impulse alone looked held: with four such on a drive line the set
/// started four changes off and cycled, for every engine of scene M1 at every step (decisions §1445).
fn begun(terms: &[Terms], start: &[f64], stood: Option<&[Stood]>) -> Vec<State> {
    terms
        .iter()
        .zip(start)
        .enumerate()
        .map(|(i, (t, &x0))| {
            if t.lo == t.hi {
                return State::Bound(t.lo);
            }
            match stood.and_then(|s| s.get(i)) {
                Some(Stood::Free) => State::Free,
                Some(Stood::Upper) if t.hi.is_finite() => State::Bound(t.hi),
                Some(Stood::Lower) if t.lo.is_finite() => State::Bound(t.lo),
                // Dry friction that slipped last time most likely slips again.
                _ if t.hi.is_finite() && x0 >= t.hi => State::Bound(t.hi),
                _ if x0 > t.lo || t.lo == f64::NEG_INFINITY => State::Free,
                _ => State::Bound(t.lo),
            }
        })
        .collect()
}

/// Puts at a bound each free row the solve left unmet: a row that depends on the other free rows (`solve_symmetric`
/// drops it) and asks for what they do not give, as a drive holding a speed and a resisting row along the same line
/// against it. The dropped row's equation is not in the solve, so its `w` is not zero; but a free row must have
/// `w = 0`, so the pair can have no solution with both free, and the row that is unmet goes to the bound it pushes
/// towards: its upper where it wants more impulse (`w < 0`), its lower where less (Cottle, Pang and Stone, *The Linear
/// Complementarity Problem*, Academic Press 1992, §4.1: a principal pivot on a singular block moves the dependent
/// variable to a bound). For a row with no finite bound that way, an equality, the row it all but repeats goes instead
/// ([`parallel_bound`]); with none it stays free. Returns whether any row moved.
///
/// `pushed`: what the answer gives each row, and the size of its terms (`dense.rs`, `products`).
fn bound_unmet(
    (m, base, pushed): (&sparse::Matrix<'_>, &[f64], &[(f64, f64)]),
    terms: &[Terms],
    free: &[usize],
    state: &mut [State],
) -> bool {
    let mut changed = false;
    for &i in free {
        let Some(t) = terms.get(i) else { continue };
        let (sum, size) = pushed.get(i).copied().unwrap_or((0.0, 0.0));
        let b = base.get(i).copied().unwrap_or(0.0);
        let w = b + sum;
        // Unmet beyond the sum's rounding: a met row's `w` is its terms' sum cancelled to a few ulps.
        if w.abs() <= 1e-9 * (b.abs() + size) {
            continue;
        }
        let to = if w < 0.0 { t.hi } else { t.lo };
        let (row, to) = if to.is_finite() {
            (i, to)
        } else if let Some(other) = parallel_bound(m, terms, free, (i, w)) {
            other
        } else {
            continue;
        };
        if let Some(s) = state.get_mut(row) {
            *s = State::Bound(to);
            changed = true;
        }
    }
    changed
}

/// The free row that a dependent equality row `i`, left at `w`, all but repeats, and the bound it goes to: the one it
/// pushes towards once the equality is met in its stead. `None` where no such row has a bound that way.
///
/// The solve keeps one row of such a set and drops the rest, and kept the bounded one: a 0.6 kg arm geared to 65 kg, its
/// stop 0.4 rad off but free since the last substep, was put on that stop with its gear left unmet by 95 rad/s, into
/// springs that held 69 MJ there (decisions §865).
fn parallel_bound(
    m: &sparse::Matrix<'_>,
    terms: &[Terms],
    free: &[usize],
    (i, w): (usize, f64),
) -> Option<(usize, f64)> {
    let size = m.at(i, i);
    free.iter().filter(|&&k| k != i).find_map(|&k| {
        let (across, other) = (m.at(i, k), m.at(k, k));
        let t = terms.get(k)?;
        // Met by the equality, the row is left at `−w` along what they share.
        let to = if w * across > 0.0 { t.hi } else { t.lo };
        let repeats = across * across > REPEATS * size * other;
        (repeats && to.is_finite()).then_some((k, to))
    })
}
