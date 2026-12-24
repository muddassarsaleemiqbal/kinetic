//! The solves of a large matrix, the separate branches of its elimination tree side by side.
//!
//! A row's forward substitution reads its descendants in the tree and its back substitution its ancestors (Liu, *The
//! role of elimination trees in sparse factorization*, SIAM J. Matrix Anal. Appl. 11(1), 1990), so two subtrees neither
//! of which holds the other can be solved at once: the branches forward side by side, the rows above them (the trunk)
//! forward and back, the branches back side by side. In a postorder each subtree is one run of rows (`tree`). Every row
//! does the same arithmetic in the same order as in the plain solve, so the answer is that one's bit for bit, however
//! many threads there are.

use core::ops::Range;

use rayon::prelude::*;

use super::Lu;
use crate::Scalar;

/// The unknowns from which a matrix's solves are made by branches.
const LARGE: usize = super::LARGE;
/// A branch's share of the matrix's entries is at most one in this many: enough branches that no thread waits long for
/// the largest, few enough that handing them out costs little.
const SHARE: usize = 24;

/// A matrix's rows as separate branches and the trunk between and above them.
#[derive(Clone, Debug, Default)]
pub(super) struct Branches {
    /// Runs of whole subtrees, in ascending rows.
    runs: Vec<Range<usize>>,
    /// The rows in none of them, in ascending runs.
    trunk: Vec<Range<usize>>,
}

impl Branches {
    /// Whether there is anything to solve side by side.
    pub(super) fn several(&self) -> bool {
        self.runs.len() > 1
    }
}

/// `v` cut into the pieces `runs` names (ascending, apart), each with where it starts.
fn cut<'a, S>(mut v: &'a mut [S], runs: &[Range<usize>]) -> Vec<(usize, &'a mut [S])> {
    let (mut at, mut out) = (0, Vec::with_capacity(runs.len()));
    for r in runs {
        let Some((_, rest)) = v.split_at_mut_checked(r.start - at) else { return out };
        let Some((piece, rest)) = rest.split_at_mut_checked(r.len()) else { return out };
        out.push((r.start, piece));
        (v, at) = (rest, r.end);
    }
    out
}

impl<S: Scalar> Lu<S> {
    /// The matrix's branches: none if it is small, or its order is not a postorder.
    pub(super) fn find_branches(&self) -> Branches {
        let n = self.len();
        if n < LARGE {
            return Branches::default();
        }
        let cap = self.stored() / SHARE;
        // Each row's subtree: its entries, its rows, and its lowest row.
        let mut tree: Vec<(usize, usize, usize)> =
            (0..n).map(|k| (self.range(k).1.saturating_sub(self.range(k).0), 1, k)).collect();
        let mut out = Branches::default();
        for k in 0..n {
            let Some(&(entries, rows, low)) = tree.get(k) else { return Branches::default() };
            if rows != k + 1 - low {
                return Branches::default();
            }
            if let Some(p) = self.parent(k).and_then(|p| tree.get_mut(p)) {
                *p = (p.0 + entries, p.1 + rows, p.2.min(low));
            }
        }
        // The largest subtrees within the cap, those side by side joined up to it.
        let mut last = 0;
        for k in 0..n {
            let Some(&(entries, _, low)) = tree.get(k) else { continue };
            let over = |p: usize| tree.get(p).is_none_or(|t| t.0 > cap);
            if entries > cap || !self.parent(k).is_none_or(over) {
                continue;
            }
            match out.runs.last_mut() {
                Some(run) if run.end == low && last + entries <= cap => {
                    run.end = k + 1;
                    last += entries;
                }
                _ => {
                    out.runs.push(low..k + 1);
                    last = entries;
                }
            }
        }
        let mut at = 0;
        for r in &out.runs {
            if at < r.start {
                out.trunk.push(at..r.start);
            }
            at = r.end;
        }
        if at < n {
            out.trunk.push(at..n);
        }
        out
    }

    /// Rows `rows` forward, `y` holding the unknowns from position `start`.
    fn forward(&self, rows: Range<usize>, start: usize, y: &mut [S]) {
        for i in rows {
            let (s, _) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(s);
            let mut acc = y.get(i - start).copied().unwrap_or(S::ZERO);
            for (&c, &l) in self.cols.get(s..d).unwrap_or(&[]).iter().zip(self.factors.get(s..d).unwrap_or(&[])) {
                acc -= l * y.get(c - start).copied().unwrap_or(S::ZERO);
            }
            if let Some(v) = y.get_mut(i - start) {
                *v = acc;
            }
        }
    }

    /// Row `i` back: `known` gives the unknowns above it.
    fn back(&self, i: usize, mut acc: S, known: impl Fn(usize) -> S) -> S {
        let (_, e) = self.range(i);
        let upper = self.diag.get(i).map_or(e, |&d| d + 1)..e;
        for (&c, &u) in self.cols.get(upper.clone()).unwrap_or(&[]).iter().zip(self.factors.get(upper).unwrap_or(&[])) {
            acc -= u * known(c);
        }
        acc * self.inverse.get(i).copied().unwrap_or(S::ZERO)
    }

    /// [`Lu::solve_using`]'s two sweeps by `branches`, from `y` holding the right-hand side in the matrix's own order;
    /// the answer goes into `b`.
    pub(super) fn solve_by_branches(&self, branches: &Branches, b: &mut [S], y: &mut Vec<S>) {
        let n = self.len();
        // The branches' answers go beside `y`, which each of them reads the trunk's from.
        y.resize(2 * n, S::ZERO);
        let Some((y, z)) = y.split_at_mut_checked(n) else { return };
        cut(y, &branches.runs).into_par_iter().with_max_len(1).for_each(|(start, piece)| {
            self.forward(start..start + piece.len(), start, piece);
        });
        for rows in &branches.trunk {
            self.forward(rows.clone(), 0, y);
        }
        for i in branches.trunk.iter().rev().flat_map(|r| r.clone().rev()) {
            let x = self.back(i, y.get(i).copied().unwrap_or(S::ZERO), |c| y.get(c).copied().unwrap_or(S::ZERO));
            for v in [y.get_mut(i), z.get_mut(i)].into_iter().flatten() {
                *v = x;
            }
        }
        let y = &*y;
        cut(z, &branches.runs).into_par_iter().with_max_len(1).for_each(|(start, piece)| {
            let end = start + piece.len();
            for i in (start..end).rev() {
                let known =
                    |c: usize| if c < end { piece.get(c - start) } else { y.get(c) }.copied().unwrap_or(S::ZERO);
                let x = self.back(i, y.get(i).copied().unwrap_or(S::ZERO), known);
                if let Some(v) = piece.get_mut(i - start) {
                    *v = x;
                }
            }
        });
        for (&i, &v) in self.perm.iter().zip(&*z) {
            if let Some(x) = b.get_mut(i) {
                *x = v;
            }
        }
    }
}
