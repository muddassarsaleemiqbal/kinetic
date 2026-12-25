//! The factor's solves: forward and back over the pattern's columns, on one thread or, where the factorisation is split,
//! each share's columns side by side.
//!
//! A share is whole subtrees of the elimination tree. Its forward values hang on its own columns alone, and its back values on its own and
//! the top's, so the shares go side by side: before the top on the way forward, after it on the way back (George, Heath, Liu and Ng,
//! "Solution of sparse positive definite systems on a hypercube", *J. Comput. Appl. Math.* 27(1-2), 1989). What the shares' columns take from
//! the top's unknowns the top takes itself, each row its blocks in elimination order, so every sum is the one thread's, term for term.
#![expect(
    clippy::indexing_slicing,
    reason = "spike: every slot, group and unknown index comes from the pattern built once over these same arrays"
)]

use super::Pattern;
use super::dense;
use super::factor::{Factor, at};
use super::pattern::Column;

/// The fewest columns whose solves the shares go through side by side: some 60 µs of work each way, more than waking the threads for it
/// takes (§1555).
const COLUMNS: usize = 1500;

impl Factor {
    /// Whether the shares solve side by side.
    fn shared(p: &Pattern) -> bool {
        !p.shares.is_empty() && p.order.len() >= COLUMNS
    }

    /// Solves the factorised system in place: `x` holds the right side, by each group's unknowns. The factor is
    /// `M S Mᵀ`, `M` block lower with the diagonals' Cholesky factors `L_kk` and the column blocks `s_k Y_jk`, `S` each
    /// group's sign: so forward `y_k = L_kk⁻¹ (b_k − Σ M_kc y_c)`, then back `x_k = L_kk⁻ᵀ s_k (y_k − Σ Y_jkᵀ x_j)`
    /// (George and Liu, 1981, §5.2; the signs as for a quasi-definite matrix, Vanderbei, "Symmetric quasidefinite
    /// matrices", SIAM J. Optim. 5(1), 1995).
    pub(crate) fn solve(&self, p: &Pattern, x: &mut [f64]) {
        self.forward_all(p, x);
        self.backward_all(p, x);
    }

    /// [`Factor::solve`], keeping its right side and forward half for the next pass. After a partial
    /// re-factorisation, a column whose path to the root nothing changed, neither its blocks (`stale`, from
    /// [`Factor::refactor`]) nor the right side below it, has the same forward value as before: its subtree alone
    /// decides it (Liu 1990). Only the other columns are made again, each from its right side less its row's blocks
    /// times their columns' values in elimination order, the same subtractions in the same order as the whole
    /// forward solve makes them, so the result is the whole solve's bit for bit. The back half is always whole.
    pub(crate) fn solve_kept(&mut self, p: &Pattern, x: &mut [f64]) {
        let reuse = self.kept
            && self.kept_rhs.len() == x.len()
            && self.kept_fwd.len() == x.len()
            && self.stale.len() == p.order.len();
        if reuse {
            self.forward_again(p, x);
        } else {
            self.kept_rhs.clear();
            self.kept_rhs.extend_from_slice(x);
            self.forward_all(p, x);
            self.kept_fwd.clear();
            self.kept_fwd.extend_from_slice(x);
            self.kept = true;
        }
        self.stale.fill(false);
        self.backward_all(p, x);
    }

    /// The forward half over every column: `y_k = L_kk⁻¹ (b_k − Σ M_kc y_c)`.
    fn forward_all(&self, p: &Pattern, x: &mut [f64]) {
        if Self::shared(p) {
            self.forward_apart(p, x);
        } else {
            self.forward(p, 0..p.order.len(), 0, x);
        }
    }

    /// [`Factor::forward_all`] by the shares side by side, then the top.
    pub(crate) fn forward_apart(&self, p: &Pattern, x: &mut [f64]) {
        let top = Self::side_by_side(p, x, |columns, base, own, _| {
            self.forward(p, columns.iter().copied(), base, own);
        });
        for &k in &p.top {
            let c = p.columns[k];
            let (o, d) = (at(c.offset), at(c.dims));
            let (done, rest) = x.split_at_mut(o);
            for (&(from, _), b) in p.row[p.row_start[k]..p.row_start[k + 1]].iter().zip(&p.left[p.row_start[k]..]) {
                let (oc, dc) = (at(b.offset), at(b.dims));
                let tmp = signed(self.sign[p.order[from]], &done[oc..oc + dc]);
                dense::sub_ax(&mut rest[..d], &self.vals[at(b.slot)], dc, &tmp);
            }
            dense::forward(&self.vals[at(c.diag)], d, &mut rest[..d]);
        }
        debug_assert_eq!(
            top,
            p.top.first().map_or(p.unknowns, |&k| at(p.columns[k].offset)),
            "the top's unknowns come last"
        );
    }

    /// The forward half over `columns`, in order, each column's values pushed down into the later rows as it is done; only into those
    /// whose unknowns stand in `x`, which begins at unknown `base`.
    fn forward(&self, p: &Pattern, columns: impl Iterator<Item = usize>, base: usize, x: &mut [f64]) {
        for k in columns {
            let c = p.columns[k];
            let (o, d) = (at(c.offset) - base, at(c.dims));
            let own = &mut x[o..o + d];
            dense::forward(&self.vals[at(c.diag)], d, own);
            let tmp = signed(self.sign[at(c.group)], own);
            for b in &p.below[p.col_start[k]..p.col_start[k + 1]] {
                let (oj, dj) = (at(b.offset) - base, at(b.dims));
                if let Some(row) = x.get_mut(oj..oj + dj) {
                    dense::sub_ax(row, &self.vals[at(b.slot)], d, &tmp);
                }
            }
        }
    }

    /// Does `work` for each share on a thread of its own: its columns, its first unknown, its unknowns in `x`, and the top's. Returns the
    /// top's first unknown.
    fn side_by_side(p: &Pattern, x: &mut [f64], work: impl Fn(&[usize], usize, &mut [f64], &[f64]) + Sync) -> usize {
        let first = p.shares.last().map_or(0, |s| s.unknowns);
        let (mut left, top) = x.split_at_mut(first);
        let (top, work) = (&*top, &work);
        rayon::scope(|scope| {
            let mut mine = None;
            let mut base = 0;
            for share in &p.shares {
                let (own, rest) = left.split_at_mut(share.unknowns - base);
                match mine {
                    None => mine = Some((share, base, own)),
                    Some(_) => scope.spawn(move |_| work(&share.columns, base, own, top)),
                }
                (left, base) = (rest, share.unknowns);
            }
            if let Some((share, base, own)) = mine {
                work(&share.columns, base, own, top);
            }
        });
        first
    }

    /// The forward half from the kept one: the redone columns, and every column on the path from a row whose right
    /// side changed, made again row by row; the rest copied.
    fn forward_again(&mut self, p: &Pattern, x: &mut [f64]) {
        for (k, &g) in p.order.iter().enumerate() {
            let (o, d) = (p.offset[g], p.dims[g]);
            if self.kept_rhs[o..o + d].iter().zip(&x[o..o + d]).any(|(a, b)| a.to_bits() != b.to_bits()) {
                let mut at = k;
                while at != usize::MAX && !self.stale[at] {
                    self.stale[at] = true;
                    at = p.parent[at];
                }
            }
        }
        self.kept_rhs.copy_from_slice(x);
        let mut tmp = [0.0; 6];
        for (k, &g) in p.order.iter().enumerate() {
            let (o, d) = (p.offset[g], p.dims[g]);
            if !self.stale[k] {
                x[o..o + d].copy_from_slice(&self.kept_fwd[o..o + d]);
                continue;
            }
            for (&(c, _), b) in p.row[p.row_start[k]..p.row_start[k + 1]].iter().zip(&p.left[p.row_start[k]..]) {
                let (oc, dc, slot, sc) = (at(b.offset), at(b.dims), at(b.slot), self.sign[p.order[c]]);
                for (t, &v) in tmp[..dc].iter_mut().zip(&self.kept_fwd[oc..oc + dc]) {
                    *t = sc * v;
                }
                dense::sub_ax(&mut x[o..o + d], &self.vals[slot], dc, &tmp);
            }
            dense::forward(&self.vals[p.diag[g]], d, &mut x[o..o + d]);
            self.kept_fwd[o..o + d].copy_from_slice(&x[o..o + d]);
        }
    }

    /// The back half over every column: `x_k = L_kk⁻ᵀ s_k (y_k − Σ Y_jkᵀ x_j)`.
    fn backward_all(&self, p: &Pattern, x: &mut [f64]) {
        if Self::shared(p) {
            self.backward_apart(p, x);
        } else {
            self.backward(p, (0..p.order.len()).rev(), (0, x), (0, &[]));
        }
    }

    /// [`Factor::backward_all`] by the top, then the shares side by side.
    pub(crate) fn backward_apart(&self, p: &Pattern, x: &mut [f64]) {
        let first = p.shares.last().map_or(0, |s| s.unknowns);
        self.backward(p, p.top.iter().rev().copied(), (first, &mut x[first..]), (0, &[]));
        Self::side_by_side(p, x, |columns, base, own, top| {
            self.backward(p, columns.iter().rev().copied(), (base, own), (first, top));
        });
    }

    /// The back half over `columns`, in order: their unknowns stand in `x`, which begins at unknown `base`, and what else they hang on
    /// in `top`, which begins at `first`.
    fn backward(
        &self,
        p: &Pattern,
        columns: impl Iterator<Item = usize>,
        (base, x): (usize, &mut [f64]),
        (first, top): (usize, &[f64]),
    ) {
        for k in columns {
            let Column { group, offset, dims, diag } = p.columns[k];
            let (o, d, s) = (at(offset) - base, at(dims), self.sign[at(group)]);
            let mut tmp = [0.0; 6];
            tmp[..d].copy_from_slice(&x[o..o + d]);
            for b in &p.below[p.col_start[k]..p.col_start[k + 1]] {
                let (oj, dj) = (at(b.offset), at(b.dims));
                let later = match x.get(oj - base..oj - base + dj) {
                    Some(own) => own,
                    None => &top[oj - first..oj - first + dj],
                };
                dense::sub_atx(&mut tmp, &self.vals[at(b.slot)], d, later);
            }
            for t in &mut tmp {
                *t *= s;
            }
            dense::backward(&self.vals[at(diag)], d, &mut tmp);
            x[o..o + d].copy_from_slice(&tmp[..d]);
        }
    }
}

/// A column's values `y` by its sign `s`.
#[inline(always)]
fn signed(s: f64, y: &[f64]) -> [f64; 6] {
    let mut out = [0.0; 6];
    for (o, &v) in out.iter_mut().zip(y) {
        *o = s * v;
    }
    out
}
