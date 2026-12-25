//! The symbolic and numeric LU factorisation, and the triangular solves.

use crate::Scalar;

mod branches;
mod many;
mod partial;
mod pattern;
mod program;
mod squares;
mod tree;

pub use squares::Squares;

/// The unknowns from which a minimum-degree order is put into the order of its elimination tree (`tree`).
const LARGE: usize = 4096;

/// Why a solve failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolveError {
    /// A pivot was zero or not finite: the network has a node no conductance reaches, or a value blew up.
    Singular,
    /// Newton's method did not converge within its iteration limit.
    NotConverged,
    /// An input that is not finite or not within its range: a step of zero or negative length.
    InvalidInput,
}

/// A sparse matrix with its fill-in, and its factorisation. A matrix stamped the same as the one last factorised
/// (bit for bit: a linear network between switchings) keeps its factorisation, so a step costs the stamp and the
/// solves alone.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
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
    /// The pattern's elimination, recorded at its first factorisation (`program`).
    recorded: program::Recorded,
    /// What a factorisation of the same matrix but for a few entries does again (`partial`).
    #[serde(skip)]
    partial: partial::Partial,
    /// The runs of rows solved side by side (`branches`), once looked for.
    #[serde(skip)]
    branches: Option<branches::Branches>,
    /// Where the factors are that a unit's squares go through (`squares`), once asked for.
    #[serde(skip)]
    places: std::sync::OnceLock<squares::Places>,
}

impl<S: Scalar> Lu<S> {
    /// The symbolic factorisation for `n` unknowns whose matrix has entries at `pairs` (original indices), in a
    /// minimum-degree order.
    pub fn symbolic(n: usize, pairs: &[(usize, usize)]) -> Self {
        let order = super::order::minimum_degree(n, pairs);
        let order = if n < LARGE { order } else { tree::postordered(&order, pairs) };
        Self::ordered(order, pairs)
    }

    /// The symbolic factorisation in the caller's elimination `order` (`order[k]` the unknown eliminated `k`-th, a
    /// permutation of `0..n`), for a matrix with entries at `pairs`. An `order` that is not a permutation is
    /// replaced by the minimum-degree one.
    pub fn ordered(order: Vec<usize>, pairs: &[(usize, usize)]) -> Self {
        let n = order.len();
        let mut pos = vec![usize::MAX; n];
        for (k, &i) in order.iter().enumerate() {
            if let Some(p) = pos.get_mut(i) {
                *p = k;
            }
        }
        if pos.contains(&usize::MAX) {
            return Self::symbolic(n, pairs);
        }
        let perm = order;
        let (row_start, cols, diag) = pattern::fill(n, pairs, &pos);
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
            recorded: program::Recorded::Unknown,
            partial: partial::Partial::default(),
            branches: None,
            places: std::sync::OnceLock::new(),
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
        self.partial.known = false;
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
            self.partial.known = false;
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
    /// Where it differs from that one in a few rows (a breaker opened in a town, one valve moved), only those rows and
    /// the ones above them in the elimination tree are done again: a row's elimination reads its own entries and the
    /// rows left of its diagonal alone, which are its descendants in the tree, so every other row would come out as it
    /// is, bit for bit (Chan and Brandwajn, *Partial matrix refactorization*, IEEE Trans. Power Systems 1(1), 1986).
    ///
    /// Row by row (Doolittle's order), each row scattered into a dense work vector so that subtracting a multiple of
    /// an earlier row's upper part costs that part's length alone, not a merge with this row's pattern as well: the
    /// sparse accumulator of Gustavson ("Two fast algorithms for sparse matrices: multiplication and permuted
    /// transposition", *ACM Trans. Math. Softw.* 4(3), 1978) and Gilbert, Moler and Schreiber ("Sparse matrices in
    /// MATLAB: design and implementation", *SIAM J. Matrix Anal. Appl.* 13(1), 1992). Every entry takes the same
    /// subtractions in the same order as a merge would give it, so the factors are the same bit for bit. The
    /// symbolic fill guarantees an earlier row's upper part lies within this row's pattern.
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] on a zero or non-finite pivot.
    pub fn factor(&mut self) -> Result<(), SolveError> {
        if !self.mark_again() {
            return Ok(());
        }
        if self.branches.is_none() {
            self.branches = Some(self.find_branches());
        }
        if matches!(self.recorded, program::Recorded::Unknown) {
            self.recorded = self.record().map_or(program::Recorded::No, program::Recorded::Yes);
        }
        let result = if let program::Recorded::Yes(p) = &self.recorded {
            p.run(&mut self.factors, &mut self.inverse, &self.partial.again)
        } else {
            self.gather_factor()
        };
        if result.is_err() {
            // No factors are left to solve with: every solve gives zero until a factorisation succeeds, never the
            // last good one's pivots against this one's factors (the determinism and safety audit, R2).
            self.factors.clear();
            self.inverse.iter_mut().for_each(|v| *v = S::ZERO);
        }
        result
    }

    /// Whether the last factorisation succeeded (an empty matrix always has).
    #[must_use]
    pub fn is_factored(&self) -> bool {
        self.is_empty() || !self.factors.is_empty()
    }

    /// [`Lu::factor`]'s numeric work without a recorded elimination: each row gathered into a work vector.
    fn gather_factor(&mut self) -> Result<(), SolveError> {
        let mut w = core::mem::take(&mut self.scratch);
        w.resize(self.len(), S::ZERO);
        let result = self.factor_with(&mut w);
        self.scratch = w;
        result
    }

    /// [`Lu::factor`]'s numeric work, with `w` a work vector of the matrix's size.
    fn factor_with(&mut self, w: &mut [S]) -> Result<(), SolveError> {
        for i in 0..self.len() {
            if !self.partial.again.get(i).copied().unwrap_or(true) {
                continue;
            }
            let (s, e) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(s);
            // A row with nothing left of its diagonal eliminates nothing: it is its own factor already, and only its
            // pivot is needed. A hydraulic rig's chains of hoses are mostly such rows.
            if s < d {
                self.eliminate_row(w, (s, d, e));
            }
            let pivot = self.factors.get(d).copied().unwrap_or(S::ZERO);
            // A pivot so small its inverse overflows is as singular as zero.
            let inverse = S::ONE / pivot;
            if pivot.magnitude() == 0.0 || !pivot.finite() || !inverse.finite() {
                return Err(SolveError::Singular);
            }
            if let Some(v) = self.inverse.get_mut(i) {
                *v = inverse;
            }
        }
        Ok(())
    }

    /// Row `(start, diagonal, end)`'s elimination by the rows before it, through the work vector `w`.
    fn eliminate_row(&mut self, w: &mut [S], (s, d, e): (usize, usize, usize)) {
        let (Some(cols), Some(row)) = (self.cols.get(s..e), self.factors.get(s..e)) else { return };
        for (&c, &v) in cols.iter().zip(row) {
            if let Some(x) = w.get_mut(c) {
                *x = v;
            }
        }
        for &k in self.cols.get(s..d).unwrap_or(&[]) {
            let l = w.get(k).copied().unwrap_or(S::ZERO) * self.inverse.get(k).copied().unwrap_or(S::ZERO);
            if let Some(x) = w.get_mut(k) {
                *x = l;
            }
            let (_, e_k) = self.range(k);
            let upper = self.diag.get(k).map_or(e_k, |&d_k| d_k + 1)..e_k;
            let (Some(cols_k), Some(u_k)) = (self.cols.get(upper.clone()), self.factors.get(upper)) else { continue };
            for (&j, &u) in cols_k.iter().zip(u_k) {
                if let Some(x) = w.get_mut(j) {
                    *x -= l * u;
                }
            }
        }
        if let (Some(cols), Some(row)) = (self.cols.get(s..e), self.factors.get_mut(s..e)) {
            for (&c, x) in cols.iter().zip(row) {
                *x = w.get(c).copied().unwrap_or(S::ZERO);
            }
        }
    }

    /// Solves `A x = b` with the last factorisation; `b` (original order) is replaced by `x`, all zero if the last
    /// factorisation failed.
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
    /// the whole matrix: nor all of a row that many others end in, a bus's, of which only the rows on the paths are read.
    /// `y` (a value for each of the rows) and `rows` are scratch.
    pub fn solve_at(&self, b: &mut [(usize, S)], y: &mut Vec<S>, rows: &mut Vec<usize>) {
        rows.clear();
        for &(i, _) in b.iter() {
            // Its path to the root, whose places rise, in among those found: from where it meets one of them it is theirs.
            let mut at = self.pos.get(i).copied();
            let first = rows.is_empty();
            while let Some(r) = at {
                if first {
                    rows.push(r);
                } else if let Err(place) = rows.binary_search(&r) {
                    rows.insert(place, r);
                } else {
                    break;
                }
                at = self.parent(r);
            }
        }
        let place = |r: usize| rows.binary_search(&r).ok();
        y.clear();
        y.resize(rows.len(), S::ZERO);
        for &(i, v) in b.iter() {
            if let Some(slot) = self.pos.get(i).and_then(|&k| y.get_mut(place(k)?)) {
                *slot += v;
            }
        }
        for (at, &i) in rows.iter().enumerate() {
            let (s, _) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(s);
            let (cols, factors) = (self.cols.get(s..d).unwrap_or(&[]), self.factors.get(s..d).unwrap_or(&[]));
            let (known, rest) = y.split_at_mut(at);
            let Some(acc) = rest.first_mut() else { break };
            if cols.len() <= known.len() {
                for (c, &l) in cols.iter().zip(factors) {
                    if let Some(&v) = rows.get(..at).and_then(|r| known.get(r.binary_search(c).ok()?)) {
                        *acc -= l * v;
                    }
                }
            } else {
                for (r, &v) in rows.iter().zip(known.iter()) {
                    if let Some(&l) = cols.binary_search(r).ok().and_then(|k| factors.get(k)) {
                        *acc -= l * v;
                    }
                }
            }
        }
        for (at, &i) in rows.iter().enumerate().rev() {
            let (_, e) = self.range(i);
            let d = self.diag.get(i).copied().unwrap_or(e);
            let (known, done) = y.split_at_mut(at + 1);
            let Some(acc) = known.last_mut() else { break };
            // What a row's upper part reads is all on its path, in order.
            let mut later = rows.iter().skip(at + 1).zip(done.iter());
            let upper = d + 1..e;
            for (c, &u) in
                self.cols.get(upper.clone()).unwrap_or(&[]).iter().zip(self.factors.get(upper).unwrap_or(&[]))
            {
                if let Some((_, &v)) = later.find(|(r, _)| *r == c) {
                    *acc -= u * v;
                }
            }
            *acc = *acc * self.inverse.get(i).copied().unwrap_or(S::ZERO);
        }
        for (i, v) in b.iter_mut() {
            *v = self.pos.get(*i).and_then(|&k| y.get(place(k)?)).copied().unwrap_or(S::ZERO);
        }
    }

    /// [`Lu::solve`] with a scratch vector of the caller's, so several solves can share one factorisation at once.
    pub fn solve_using(&self, b: &mut [S], y: &mut Vec<S>) {
        y.clear();
        y.extend(self.perm.iter().map(|&i| b.get(i).copied().unwrap_or(S::ZERO)));
        if let Some(branches) = self.branches.as_ref().filter(|b| b.several()) {
            return self.solve_by_branches(branches, b, y);
        }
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
