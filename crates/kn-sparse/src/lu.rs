//! The symbolic and numeric LU factorisation, and the triangular solves.

use std::collections::BTreeSet;

use crate::Scalar;

mod many;

/// Why a solve failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolveError {
    /// A pivot was zero or not finite: the network has a node no conductance reaches, or a value blew up.
    Singular,
    /// Newton's method did not converge within its iteration limit.
    NotConverged,
}

/// A sparse matrix with its fill-in, and its factorisation. A matrix stamped the same as the one last factorised
/// (bit for bit: a linear network between switchings) keeps its factorisation, so a step costs the stamp and the
/// solves alone.
#[derive(Clone, Debug)]
pub struct Lu<S: Scalar> {
    /// `perm[k]` is the original unknown at position `k`.
    perm: Vec<usize>,
    /// `pos[i]` is the position of original unknown `i`.
    pos: Vec<usize>,
    /// Rows in permuted positions: `row_start[k]..row_start[k + 1]` index `cols` and `vals`.
    row_start: Vec<usize>,
    cols: Vec<usize>,
    /// Where each row's diagonal is in `cols`.
    diag: Vec<usize>,
    /// The matrix as stamped.
    vals: Vec<S>,
    /// The matrix the factorisation was made from, and the factors: `L` below the diagonal (its unit diagonal not
    /// stored), `U` on and above it; empty until the first factorisation, and after a failed one.
    of: Vec<S>,
    factors: Vec<S>,
    /// Each row's pivot inverted, so the solves multiply.
    inverse: Vec<S>,
    scratch: Vec<S>,
}

impl<S: Scalar> Lu<S> {
    /// The symbolic factorisation for `n` unknowns whose matrix has entries at `pairs` (original indices).
    pub fn symbolic(n: usize, pairs: &[(usize, usize)]) -> Self {
        let perm = super::order::minimum_degree(n, pairs);
        let mut pos = vec![0; n];
        for (k, &i) in perm.iter().enumerate() {
            if let Some(p) = pos.get_mut(i) {
                *p = k;
            }
        }
        let at = |i: usize| pos.get(i).copied().unwrap_or(0);
        let mut rows: Vec<BTreeSet<usize>> = (0..n).map(|k| BTreeSet::from([k])).collect();
        for &(a, b) in pairs {
            if a < n && b < n {
                let (ra, rb) = (at(a), at(b));
                // The pattern is kept symmetric, so the lower part of a row is the upper part of its column.
                if let Some(r) = rows.get_mut(ra) {
                    r.insert(rb);
                }
                if let Some(r) = rows.get_mut(rb) {
                    r.insert(ra);
                }
            }
        }
        for i in 0..n {
            let mut k = 0;
            loop {
                let next = rows.get(i).and_then(|r| r.range(k..i).next().copied());
                let Some(kk) = next else { break };
                let upper: Vec<usize> = rows.get(kk).map(|r| r.range(kk + 1..).copied().collect()).unwrap_or_default();
                if let Some(r) = rows.get_mut(i) {
                    r.extend(upper);
                }
                k = kk + 1;
            }
        }
        let mut row_start = Vec::with_capacity(n + 1);
        let mut cols = Vec::new();
        let mut diag = Vec::with_capacity(n);
        for (k, r) in rows.iter().enumerate() {
            row_start.push(cols.len());
            for &c in r {
                if c == k {
                    diag.push(cols.len());
                }
                cols.push(c);
            }
        }
        row_start.push(cols.len());
        let vals = vec![S::ZERO; cols.len()];
        Self {
            perm,
            pos,
            row_start,
            cols,
            diag,
            vals,
            of: Vec::new(),
            factors: Vec::new(),
            inverse: vec![S::ZERO; n],
            scratch: vec![S::ZERO; n],
        }
    }

    /// Unknowns.
    #[must_use]
    pub fn len(&self) -> usize {
        self.perm.len()
    }

    /// Whether there are no unknowns.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.perm.is_empty()
    }

    /// Entries stored, fill-in included.
    #[must_use]
    pub fn stored(&self) -> usize {
        self.cols.len()
    }

    /// Sets every value to zero, ready for a new stamp.
    pub fn clear(&mut self) {
        self.vals.iter_mut().for_each(|v| *v = S::ZERO);
    }

    fn range(&self, k: usize) -> (usize, usize) {
        (self.row_start.get(k).copied().unwrap_or(0), self.row_start.get(k + 1).copied().unwrap_or(0))
    }

    /// Where the entry at (row, column), original indices, is stored, for [`Lu::add_at`]; `None` if it is not in the
    /// pattern. Found once per pattern, it spares each stamp a search per entry.
    #[must_use]
    pub fn slot(&self, row: usize, col: usize) -> Option<usize> {
        let (&r, &c) = (self.pos.get(row)?, self.pos.get(col)?);
        let (s, e) = self.range(r);
        self.cols.get(s..e)?.binary_search(&c).ok().map(|i| s + i)
    }

    /// The matrix as stamped, in its stored order (for [`Lu::set_values`] and [`Lu::multiply`]).
    #[must_use]
    pub fn values(&self) -> &[S] {
        &self.vals
    }

    /// Sets the matrix to `values`, as [`Lu::values`] gave them; ignored if their count differs.
    pub fn set_values(&mut self, values: &[S]) {
        if values.len() == self.vals.len() {
            self.vals.copy_from_slice(values);
        }
    }

    /// `y = A x` for the matrix whose stored values are `values` (as [`Lu::values`] gives them), `x` and `y` in the
    /// original order; fill-in entries are zero in a stamped matrix and add nothing.
    pub fn multiply(&self, values: &[S], x: &[S], y: &mut [S]) {
        for (k, &i) in self.perm.iter().enumerate() {
            let (s, e) = self.range(k);
            let mut acc = S::ZERO;
            for (&c, &a) in self.cols.get(s..e).unwrap_or(&[]).iter().zip(values.get(s..e).unwrap_or(&[])) {
                acc += a * self.perm.get(c).and_then(|&j| x.get(j)).copied().unwrap_or(S::ZERO);
            }
            if let Some(slot) = y.get_mut(i) {
                *slot = acc;
            }
        }
    }

    /// Adds `v` to the entry stored at `slot` (from [`Lu::slot`]).
    pub fn add_at(&mut self, slot: usize, v: S) {
        if let Some(x) = self.vals.get_mut(slot) {
            *x += v;
        }
    }

    /// Adds `v` at (row, column) in original indices. `false` if the entry is not in the pattern.
    pub fn add(&mut self, row: usize, col: usize, v: S) -> bool {
        let (Some(&r), Some(&c)) = (self.pos.get(row), self.pos.get(col)) else { return false };
        let (s, e) = self.range(r);
        let Some(cols) = self.cols.get(s..e) else { return false };
        match cols.binary_search(&c) {
            Ok(i) => {
                if let Some(x) = self.vals.get_mut(s + i) {
                    *x += v;
                }
                true
            }
            Err(_) => false,
        }
    }

    /// Factorises the matrix as stamped, unless it is the one already factorised.
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] on a zero or non-finite pivot.
    pub fn factor(&mut self) -> Result<(), SolveError> {
        if !self.factors.is_empty() && self.of == self.vals {
            return Ok(());
        }
        self.of.clone_from(&self.vals);
        self.factors.clone_from(&self.vals);
        for i in 0..self.len() {
            let (s, _) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(s);
            for p in s..d {
                let k = self.cols.get(p).copied().unwrap_or(0);
                let l =
                    self.factors.get(p).copied().unwrap_or(S::ZERO) * self.inverse.get(k).copied().unwrap_or(S::ZERO);
                if let Some(x) = self.factors.get_mut(p) {
                    *x = l;
                }
                self.eliminate(i, p + 1, k, l);
            }
            let pivot = self.factors.get(d).copied().unwrap_or(S::ZERO);
            if pivot.magnitude() == 0.0 || !pivot.finite() {
                self.factors.clear();
                return Err(SolveError::Singular);
            }
            if let Some(v) = self.inverse.get_mut(i) {
                *v = S::ONE / pivot;
            }
        }
        Ok(())
    }

    /// Row `i` (searched from index `from`) −= `l` × the upper part of row `k`. Row `k` comes before row `i`, so
    /// the two are split apart and walked together.
    fn eliminate(&mut self, i: usize, from: usize, k: usize, l: S) {
        let (_, e_i) = self.range(i);
        let (_, e_k) = self.range(k);
        let d_k = self.diag.get(k).copied().unwrap_or(e_k);
        if d_k + 1 > from || from > e_i {
            return;
        }
        let (head, tail) = self.factors.split_at_mut(from);
        let (Some(upper), Some(cols_k)) = (head.get(d_k + 1..e_k), self.cols.get(d_k + 1..e_k)) else { return };
        let (Some(row), Some(cols_i)) = (tail.get_mut(..e_i - from), self.cols.get(from..e_i)) else { return };
        let mut pi = 0;
        for (&j, &u) in cols_k.iter().zip(upper) {
            while cols_i.get(pi).is_some_and(|&c| c < j) {
                pi += 1;
            }
            if let Some(x) = row.get_mut(pi) {
                *x -= l * u;
            }
        }
    }

    /// Solves `A x = b` with the last factorisation; `b` (original order) is replaced by `x`.
    pub fn solve(&mut self, b: &mut [S]) {
        let mut y = core::mem::take(&mut self.scratch);
        self.solve_using(b, &mut y);
        self.scratch = y;
    }

    /// The row after `k` on its path to the root of the elimination tree: the first column of its upper part (the
    /// pattern is symmetric, so that is its parent; Liu, *The role of elimination trees in sparse factorization*,
    /// SIAM J. Matrix Anal. Appl. 11(1), 1990).
    fn parent(&self, k: usize) -> Option<usize> {
        let (_, e) = self.range(k);
        let d = self.diag.get(k).copied()?;
        if d + 1 < e { self.cols.get(d + 1).copied() } else { None }
    }

    /// Solves `A x = b` for a `b` that is zero but at a few unknowns, and gives `x` at those unknowns alone: `b`'s
    /// entries (original index, value) are replaced by `x` there. Only the rows on their paths to the root of the
    /// elimination tree are touched (Gilbert & Peierls, *Sparse partial pivoting in time proportional to arithmetic
    /// operations*, SIAM J. Sci. Stat. Comput. 9(5), 1988), so a port's few terminals cost the depth of the tree, not
    /// the whole matrix. `y` and `rows` are scratch, `y` left all zero (it grows to the matrix's size).
    pub fn solve_at(&self, b: &mut [(usize, S)], y: &mut Vec<S>, rows: &mut Vec<usize>) {
        y.resize(self.len(), S::ZERO);
        rows.clear();
        for &(i, v) in b.iter() {
            let Some(&k) = self.pos.get(i) else { continue };
            if let Some(slot) = y.get_mut(k) {
                *slot += v;
            }
            let mut at = Some(k);
            while let Some(r) = at {
                rows.push(r);
                at = self.parent(r);
            }
        }
        rows.sort_unstable();
        rows.dedup();
        for &i in rows.iter() {
            let (s, _) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(s);
            let mut acc = y.get(i).copied().unwrap_or(S::ZERO);
            for (&c, &l) in self.cols.get(s..d).unwrap_or(&[]).iter().zip(self.factors.get(s..d).unwrap_or(&[])) {
                acc -= l * y.get(c).copied().unwrap_or(S::ZERO);
            }
            if let Some(v) = y.get_mut(i) {
                *v = acc;
            }
        }
        for &i in rows.iter().rev() {
            let (_, e) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(e);
            let mut acc = y.get(i).copied().unwrap_or(S::ZERO);
            let upper = d + 1..e;
            for (&c, &u) in
                self.cols.get(upper.clone()).unwrap_or(&[]).iter().zip(self.factors.get(upper).unwrap_or(&[]))
            {
                acc -= u * y.get(c).copied().unwrap_or(S::ZERO);
            }
            if let Some(v) = y.get_mut(i) {
                *v = acc * self.inverse.get(i).copied().unwrap_or(S::ZERO);
            }
        }
        for (i, v) in b.iter_mut() {
            *v = self.pos.get(*i).and_then(|&k| y.get(k)).copied().unwrap_or(S::ZERO);
        }
        for &i in rows.iter() {
            if let Some(v) = y.get_mut(i) {
                *v = S::ZERO;
            }
        }
    }

    /// [`Lu::solve`] with a scratch vector of the caller's, so several solves can share one factorisation at once.
    pub fn solve_using(&self, b: &mut [S], y: &mut Vec<S>) {
        y.clear();
        y.extend(self.perm.iter().map(|&i| b.get(i).copied().unwrap_or(S::ZERO)));
        for i in 0..self.len() {
            let (s, _) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(s);
            let mut acc = y.get(i).copied().unwrap_or(S::ZERO);
            for (&c, &l) in self.cols.get(s..d).unwrap_or(&[]).iter().zip(self.factors.get(s..d).unwrap_or(&[])) {
                acc -= l * y.get(c).copied().unwrap_or(S::ZERO);
            }
            if let Some(v) = y.get_mut(i) {
                *v = acc;
            }
        }
        for i in (0..self.len()).rev() {
            let (_, e) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(e);
            let mut acc = y.get(i).copied().unwrap_or(S::ZERO);
            let upper = d + 1..e;
            for (&c, &u) in
                self.cols.get(upper.clone()).unwrap_or(&[]).iter().zip(self.factors.get(upper).unwrap_or(&[]))
            {
                acc -= u * y.get(c).copied().unwrap_or(S::ZERO);
            }
            if let Some(v) = y.get_mut(i) {
                *v = acc * self.inverse.get(i).copied().unwrap_or(S::ZERO);
            }
        }
        for (k, &i) in self.perm.iter().enumerate() {
            if let (Some(x), Some(&v)) = (b.get_mut(i), y.get(k)) {
                *x = v;
            }
        }
    }
}

#[cfg(test)]
mod tests;
