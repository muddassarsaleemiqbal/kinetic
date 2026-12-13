//! The numeric block `LDLᵀ`, right-looking over the pattern's columns, and its solve.
#![expect(
    clippy::indexing_slicing,
    reason = "spike: every slot, group and unknown index comes from the pattern built once over these same arrays"
)]

use super::Pattern;
use super::dense::{self, Block};

/// The factor's numbers: the blocks (the matrix's own before `factor`, `L`'s after) and each diagonal's Cholesky.
#[derive(Clone, Debug)]
pub(crate) struct Factor {
    /// Every slot's block.
    pub vals: Vec<Block>,
    /// Each group's diagonal Cholesky factor, by group.
    chol: Vec<Block>,
    /// Each group's sign: `+1` for a body (positive definite), `−1` for a row group (negative definite).
    pub sign: Vec<f64>,
    /// Scratch: a column's blocks before they are scaled.
    w: Vec<Block>,
    /// Pivots raised to the floor in the last factorisation.
    pub raised: usize,
}

/// The smallest pivot a diagonal block's Cholesky keeps.
const FLOOR: f64 = 1e-14;

impl Factor {
    /// Zeroed numbers for `p`, with each group's sign.
    pub(crate) fn new(p: &Pattern, sign: Vec<f64>) -> Self {
        let widest = (0..p.order.len()).map(|k| p.col_start[k + 1] - p.col_start[k]).max().unwrap_or(0);
        Self {
            vals: vec![[0.0; 36]; p.slots],
            chol: vec![[0.0; 36]; p.dims.len()],
            sign,
            w: vec![[0.0; 36]; widest],
            raised: 0,
        }
    }

    /// Clears every block.
    pub(crate) fn clear(&mut self) {
        for v in &mut self.vals {
            *v = [0.0; 36];
        }
    }

    /// Factorises in place.
    pub(crate) fn factor(&mut self, p: &Pattern) {
        self.raised = 0;
        for (k, &g) in p.order.iter().enumerate() {
            let d = p.dims[g];
            let s = self.sign[g];
            let (l, raised) = dense::cholesky(&self.vals[p.diag[g]], d, s, FLOOR);
            self.raised += usize::from(raised);
            self.chol[g] = l;
            let (c0, c1) = (p.col_start[k], p.col_start[k + 1]);
            for (e, &(j, slot)) in p.col[c0..c1].iter().enumerate() {
                self.w[e] = self.vals[slot];
                let mut out = [0.0; 36];
                dense::right_inverse(&self.w[e], p.dims[j], &l, d, s, &mut out);
                self.vals[slot] = out;
            }
            for &(target, a, b) in &p.upd[p.upd_start[k]..p.upd_start[k + 1]] {
                let (ja, sa) = p.col[a];
                let jb = p.col[b].0;
                let la = self.vals[sa];
                dense::sub_abt(&mut self.vals[target], &la, p.dims[ja], &self.w[b - c0], p.dims[jb], d);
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
}
