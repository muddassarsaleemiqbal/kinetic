//! The symbolic and numeric LU factorisation, and the triangular solves.

use std::collections::BTreeSet;

use crate::Scalar;

/// Why a solve failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolveError {
    /// A pivot was zero or not finite: the network has a node no conductance reaches, or a value blew up.
    Singular,
    /// Newton's method did not converge within its iteration limit.
    NotConverged,
}

/// A sparse matrix with its fill-in, factorised in place.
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
    vals: Vec<S>,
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
        Self { perm, pos, row_start, cols, diag, vals, scratch: vec![S::ZERO; n] }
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

    /// Factorises the values in place.
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] on a zero or non-finite pivot.
    pub fn factor(&mut self) -> Result<(), SolveError> {
        for i in 0..self.len() {
            let (s, _) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(s);
            for p in s..d {
                let k = self.cols.get(p).copied().unwrap_or(0);
                let pivot = self.vals.get(self.diag.get(k).copied().unwrap_or(0)).copied().unwrap_or(S::ZERO);
                let l = self.vals.get(p).copied().unwrap_or(S::ZERO) / pivot;
                if let Some(x) = self.vals.get_mut(p) {
                    *x = l;
                }
                self.eliminate(i, p + 1, k, l);
            }
            let pivot = self.vals.get(d).copied().unwrap_or(S::ZERO);
            if pivot.magnitude() == 0.0 || !pivot.finite() {
                return Err(SolveError::Singular);
            }
        }
        Ok(())
    }

    /// Row `i` (searched from index `from`) −= `l` × the upper part of row `k`.
    fn eliminate(&mut self, i: usize, from: usize, k: usize, l: S) {
        let (_, e_i) = self.range(i);
        let (_, e_k) = self.range(k);
        let d_k = self.diag.get(k).copied().unwrap_or(e_k);
        let mut pi = from;
        for q in d_k + 1..e_k {
            let (Some(&j), Some(&u)) = (self.cols.get(q), self.vals.get(q)) else { continue };
            while pi < e_i && self.cols.get(pi).is_some_and(|&c| c < j) {
                pi += 1;
            }
            if let Some(x) = self.vals.get_mut(pi) {
                *x -= l * u;
            }
        }
    }

    /// Solves `A x = b` with the factorised values; `b` (original order) is replaced by `x`.
    pub fn solve(&mut self, b: &mut [S]) {
        let mut y = core::mem::take(&mut self.scratch);
        y.clear();
        y.extend(self.perm.iter().map(|&i| b.get(i).copied().unwrap_or(S::ZERO)));
        for i in 0..self.len() {
            let (s, _) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(s);
            let mut acc = y.get(i).copied().unwrap_or(S::ZERO);
            for p in s..d {
                acc -= self.vals.get(p).copied().unwrap_or(S::ZERO)
                    * self.cols.get(p).and_then(|&c| y.get(c)).copied().unwrap_or(S::ZERO);
            }
            if let Some(v) = y.get_mut(i) {
                *v = acc;
            }
        }
        for i in (0..self.len()).rev() {
            let (_, e) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(e);
            let mut acc = y.get(i).copied().unwrap_or(S::ZERO);
            for p in d + 1..e {
                acc -= self.vals.get(p).copied().unwrap_or(S::ZERO)
                    * self.cols.get(p).and_then(|&c| y.get(c)).copied().unwrap_or(S::ZERO);
            }
            let pivot = self.vals.get(d).copied().unwrap_or(S::ONE);
            if let Some(v) = y.get_mut(i) {
                *v = acc / pivot;
            }
        }
        for (k, &i) in self.perm.iter().enumerate() {
            if let (Some(x), Some(&v)) = (b.get_mut(i), y.get(k)) {
                *x = v;
            }
        }
        self.scratch = y;
    }
}
