//! The numeric block `LDLᵀ`, right-looking over the pattern's columns, and its solve; and a partial
//! re-factorisation that redoes only the columns on the elimination-tree paths of the blocks a pass changed (a change
//! to column `k` reaches only `k` and its ancestors: Liu, "The role of elimination trees in sparse factorization",
//! SIAM J. Matrix Anal. Appl. 11(1), 1990; Davis and Hager, "Multiple-rank modifications of a sparse Cholesky
//! factorization", SIAM J. Matrix Anal. Appl. 22(4), 2001).
#![expect(
    clippy::indexing_slicing,
    reason = "spike: every slot, group and unknown index comes from the pattern built once over these same arrays"
)]

use super::Pattern;
use super::dense::{self, Block};

/// The factor's numbers: the assembled matrix, `L`'s blocks and each diagonal's Cholesky.
#[derive(Clone, Debug)]
pub(crate) struct Factor {
    /// Every slot's block of the assembled matrix.
    pub a: Vec<Block>,
    /// The matrix the factor was last made from (kept only while saving).
    last: Vec<Block>,
    /// Every column slot's block of `L` after a factorisation (a diagonal slot's is unused: its Cholesky is in
    /// `chol`).
    vals: Vec<Block>,
    /// The factorisation's working matrix: the assembled one, less the updates as they come, so that after it every
    /// slot holds its block just before its column was scaled (`W` for a column slot, the block a diagonal's Cholesky
    /// was taken of), which is what a partial re-factorisation gathers from.
    pre: Vec<Block>,
    /// By position: whether a partial re-factorisation redoes it.
    mark: Vec<bool>,
    /// By group: whether its pivot was raised.
    lifted: Vec<bool>,
    /// Each group's diagonal Cholesky factor, by group.
    chol: Vec<Block>,
    /// Each group's sign: `+1` for a body (positive definite), `−1` for a row group (negative definite).
    pub sign: Vec<f64>,
    /// Pivots raised to the floor in the last factorisation.
    pub raised: usize,
}

/// The smallest pivot a diagonal block's Cholesky keeps.
const FLOOR: f64 = 1e-14;

impl Factor {
    /// Zeroed numbers for `p`, with each group's sign.
    pub(crate) fn new(p: &Pattern, sign: Vec<f64>) -> Self {
        Self {
            a: vec![[0.0; 36]; p.slots],
            last: Vec::new(),
            vals: vec![[0.0; 36]; p.slots],
            pre: vec![[0.0; 36]; p.slots],
            mark: vec![false; p.order.len()],
            lifted: vec![false; p.dims.len()],
            chol: vec![[0.0; 36]; p.dims.len()],
            sign,
            raised: 0,
        }
    }

    /// Clears the assembled matrix.
    pub(crate) fn clear(&mut self) {
        for v in &mut self.a {
            *v = [0.0; 36];
        }
    }

    /// Factorises the assembled matrix; with `save`, keeps what a partial re-factorisation needs. The updates go
    /// into the working matrix and each column is scaled out of it into `L`, so no block is copied on the way.
    pub(crate) fn factor(&mut self, p: &Pattern, save: bool) {
        self.pre.clone_from(&self.a);
        if save {
            self.last.clone_from(&self.a);
        }
        self.raised = 0;
        for (k, &g) in p.order.iter().enumerate() {
            let d = p.dims[g];
            let s = self.sign[g];
            let (l, raised) = dense::cholesky(&self.pre[p.diag[g]], d, s, FLOOR);
            self.raised += usize::from(raised);
            self.lifted[g] = raised;
            self.chol[g] = l;
            let (c0, c1) = (p.col_start[k], p.col_start[k + 1]);
            for &(j, slot) in &p.col[c0..c1] {
                dense::right_inverse(&self.pre[slot], p.dims[j], &l, d, s, &mut self.vals[slot]);
            }
            for &(target, a, b) in &p.upd[p.upd_start[k]..p.upd_start[k + 1]] {
                let (ja, sa) = p.col[a];
                let (jb, sb) = p.col[b];
                if let Some((t, w)) = pair(&mut self.pre, target, sb) {
                    dense::sub_abt(t, &self.vals[sa], p.dims[ja], w, p.dims[jb], d);
                }
            }
        }
    }

    /// Solves the factorised system in place: `x` holds the right side, by each group's unknowns.
    pub(crate) fn solve(&self, p: &Pattern, x: &mut [f64]) {
        let mut tmp = [0.0; 6];
        for (k, &g) in p.order.iter().enumerate() {
            let (o, d) = (p.offset[g], p.dims[g]);
            tmp[..d].copy_from_slice(&x[o..o + d]);
            for &(j, slot) in &p.col[p.col_start[k]..p.col_start[k + 1]] {
                let (oj, dj) = (p.offset[j], p.dims[j]);
                dense::sub_ax(&mut x[oj..oj + dj], &self.vals[slot], dj, d, &tmp[..d]);
            }
        }
        for (g, &d) in p.dims.iter().enumerate() {
            let o = p.offset[g];
            dense::solve(&self.chol[g], d, self.sign[g], &mut x[o..o + d]);
        }
        for (k, &g) in p.order.iter().enumerate().rev() {
            let (o, d) = (p.offset[g], p.dims[g]);
            tmp[..d].copy_from_slice(&x[o..o + d]);
            for &(j, slot) in &p.col[p.col_start[k]..p.col_start[k + 1]] {
                let (oj, dj) = (p.offset[j], p.dims[j]);
                dense::sub_atx(&mut tmp[..d], &self.vals[slot], dj, d, &x[oj..oj + dj]);
            }
            x[o..o + d].copy_from_slice(&tmp[..d]);
        }
    }

    /// Re-factorises after the assembled matrix changed since the last saving `factor` or this, redoing only the
    /// columns on the changed blocks' paths to the root; the number redone, or `None` when nothing was saved. A
    /// redone column's blocks are made again from the matrix and every update into them, in a full factorisation's
    /// order and from the same numbers, so the result is a full factorisation's bit for bit.
    pub(crate) fn refactor(&mut self, p: &Pattern) -> Option<usize> {
        if self.pre.len() != p.slots || self.last.len() != p.slots {
            return None;
        }
        self.mark.fill(false);
        for (slot, (new, old)) in self.a.iter().zip(&mut self.last).enumerate() {
            if new == old {
                continue;
            }
            *old = *new;
            let mut k = p.owner[slot];
            while k != usize::MAX && !self.mark[k] {
                self.mark[k] = true;
                k = p.parent[k];
            }
        }
        let mut redone = 0;
        for k in 0..p.order.len() {
            if self.mark[k] {
                self.redo(p, k);
                redone += 1;
            }
        }
        self.raised = self.lifted.iter().filter(|&&r| r).count();
        Some(redone)
    }

    /// Slot `slot`'s block before its column is scaled: the matrix's, less every update into it in order.
    fn gather(&mut self, p: &Pattern, slot: usize) {
        let mut t = self.a[slot];
        for &(c, u) in &p.into[p.into_start[slot]..p.into_start[slot + 1]] {
            let (_, ea, eb) = p.upd[u];
            let (ja, sa) = p.col[ea];
            let (jb, sb) = p.col[eb];
            dense::sub_abt(&mut t, &self.vals[sa], p.dims[ja], &self.pre[sb], p.dims[jb], p.dims[p.order[c]]);
        }
        self.pre[slot] = t;
    }

    /// Makes column `k` again from its blocks before scaling, gathered.
    fn redo(&mut self, p: &Pattern, k: usize) {
        let g = p.order[k];
        let (d, s) = (p.dims[g], self.sign[g]);
        let (c0, c1) = (p.col_start[k], p.col_start[k + 1]);
        self.gather(p, p.diag[g]);
        let (l, raised) = dense::cholesky(&self.pre[p.diag[g]], d, s, FLOOR);
        self.lifted[g] = raised;
        self.chol[g] = l;
        for &(j, slot) in &p.col[c0..c1] {
            self.gather(p, slot);
            dense::right_inverse(&self.pre[slot], p.dims[j], &l, d, s, &mut self.vals[slot]);
        }
    }
}

/// A target block to update and a different block to read, from one slice; `None` if they are the same block (the
/// pattern never asks for that: an update's target is in a later column than the block it reads).
fn pair(v: &mut [Block], target: usize, read: usize) -> Option<(&mut Block, &Block)> {
    if target < read {
        let (lo, hi) = v.split_at_mut(read);
        Some((lo.get_mut(target)?, hi.first()?))
    } else if target > read {
        let (lo, hi) = v.split_at_mut(target);
        Some((hi.first_mut()?, lo.get(read)?))
    } else {
        None
    }
}
