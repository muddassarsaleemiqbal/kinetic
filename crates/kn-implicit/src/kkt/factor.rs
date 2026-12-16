//! The numeric block `LDLᵀ`, right-looking over the pattern's columns or split across threads by subtrees, and its
//! solve; and a partial re-factorisation that redoes only the columns on the elimination-tree paths of the blocks a
//! pass changed (a change to column `k` reaches only `k` and its ancestors: Liu, "The role of elimination trees in sparse factorization",
//! SIAM J. Matrix Anal. Appl. 11(1), 1990; Davis and Hager, "Multiple-rank modifications of a sparse Cholesky
//! factorization", SIAM J. Matrix Anal. Appl. 22(4), 2001).
#![expect(
    clippy::indexing_slicing,
    reason = "spike: every slot, group and unknown index comes from the pattern built once over these same arrays"
)]

use super::Pattern;
use super::dense::{self, Block};
use super::split::{Late, Share};

/// The factor's numbers: the assembled matrix, `L`'s blocks and each diagonal's Cholesky.
#[derive(Clone, Debug)]
pub(crate) struct Factor {
    /// Every slot's block of the assembled matrix.
    pub a: Vec<Block>,
    /// Whether the last factorisation kept what a partial re-factorisation needs.
    saved: bool,
    /// The blocks assembly is about to write since the last factorisation, each as it was: the only blocks that can
    /// have changed.
    touched: Vec<(usize, Block)>,
    /// Every slot's block of the factor: `L`'s for a column slot, the diagonal's Cholesky for a diagonal slot.
    vals: Vec<Block>,
    /// The factorisation's working matrix: the assembled one, less the updates as they come, so that after it every
    /// slot holds its block just before its column was scaled (`W` for a column slot, the block a diagonal's Cholesky
    /// was taken of), which is what a partial re-factorisation gathers from.
    pre: Vec<Block>,
    /// The products of the shares' updates into the top, made side by side and subtracted in order after.
    cross: Vec<Block>,
    /// By position: whether a partial re-factorisation redoes it.
    mark: Vec<bool>,
    /// By slot: whether a diagonal slot's pivot was raised.
    lifted: Vec<bool>,
    /// Each group's sign: `+1` for a body (positive definite), `−1` for a row group (negative definite).
    pub sign: Vec<f64>,
    /// Pivots raised to the floor in the last factorisation.
    pub raised: usize,
}

/// The smallest pivot a diagonal block's Cholesky keeps.
const FLOOR: f64 = 1e-14;

/// The slots `base..` of the working matrix, the factor and the raised pivots, which one thread owns.
struct Part<'a> {
    base: usize,
    pre: &'a mut [Block],
    vals: &'a mut [Block],
    lifted: &'a mut [bool],
}

impl Factor {
    /// Zeroed numbers for `p`, with each group's sign.
    pub(crate) fn new(p: &Pattern, sign: Vec<f64>) -> Self {
        Self {
            a: vec![[0.0; 36]; p.slots],
            saved: false,
            touched: Vec::new(),
            vals: vec![[0.0; 36]; p.slots],
            pre: vec![[0.0; 36]; p.slots],
            cross: vec![[0.0; 36]; p.cross],
            mark: vec![false; p.order.len()],
            lifted: vec![false; p.slots],
            sign,
            raised: 0,
        }
    }

    /// Factorises the assembled matrix; with `save`, keeps what a partial re-factorisation needs. Split across
    /// threads where the pattern is split; otherwise right-looking: the updates go into the working matrix and each
    /// column is scaled out of it into `L`, so no block is copied on the way.
    pub(crate) fn factor(&mut self, p: &Pattern, save: bool) {
        if p.shares.is_empty() {
            self.right_looking(p);
        } else {
            self.split(p);
        }
        self.saved = save;
        self.touched.clear();
        self.raised = self.lifted.iter().filter(|&&r| r).count();
    }

    /// The whole factorisation on this thread, column by column, each column's updates applied as it is scaled.
    /// Each block is copied from the assembled matrix at the step that first reads it ([`Pattern::fresh`]), not all
    /// before the first column: the same numbers in the same order, read while the block is about to be used (§73).
    fn right_looking(&mut self, p: &Pattern) {
        let lazy = p.fresh.len() == self.a.len() && p.fresh_start.len() == p.order.len() + 1;
        if !lazy {
            self.pre.clone_from(&self.a);
        }
        let mut whole = Part { base: 0, pre: &mut self.pre, vals: &mut self.vals, lifted: &mut self.lifted };
        for k in 0..p.order.len() {
            if lazy {
                for &slot in &p.fresh[p.fresh_start[k]..p.fresh_start[k + 1]] {
                    whole.pre[slot] = self.a[slot];
                }
            }
            scale(p, &self.sign, &mut whole, k);
            let d = p.dims[p.order[k]];
            for &(target, a, b) in &p.upd[p.upd_start[k]..p.upd_start[k + 1]] {
                let (ja, sa) = p.col[a];
                let (jb, sb) = p.col[b];
                if let Some((t, w)) = pair(whole.pre, target, sb) {
                    update(t, &whole.vals[sa], (a, p.dims[ja]), w, (b, p.dims[jb]), d);
                }
            }
        }
    }

    /// The shares' subtrees side by side, each right-looking within its own slots (an update into a slot above
    /// them waits), then the top: its columns scaled and every update into its slots applied, in a whole
    /// factorisation's order. Every block is made from the same numbers in the same order as by `right_looking`, so
    /// the two agree bit for bit.
    fn split(&mut self, p: &Pattern) {
        let (a, sign) = (&self.a, &self.sign);
        let mut parts = Vec::with_capacity(p.shares.len());
        let (mut pre, mut vals, mut lifted) = (&mut self.pre[..], &mut self.vals[..], &mut self.lifted[..]);
        let mut cross = &mut self.cross[..];
        let (mut base, mut cross_base) = (0, 0);
        for share in &p.shares {
            let len = share.end - base;
            let (hp, tp) = pre.split_at_mut(len);
            let (hv, tv) = vals.split_at_mut(len);
            let (hl, tl) = lifted.split_at_mut(len);
            let (hc, tc) = cross.split_at_mut(share.cross_end - cross_base);
            parts.push((share, Part { base, pre: hp, vals: hv, lifted: hl }, hc));
            (pre, vals, lifted, cross, base, cross_base) = (tp, tv, tl, tc, share.end, share.cross_end);
        }
        pre.copy_from_slice(&a[base..]);
        let mut first = None;
        rayon::scope(|scope| {
            let mut rest = parts.into_iter();
            first = rest.next();
            for (share, mut part, out) in rest {
                scope.spawn(move |_| share_work(p, a, sign, share, &mut part, out));
            }
            if let Some((share, part, out)) = first.as_mut() {
                share_work(p, a, sign, share, part, out);
            }
        });
        let mut whole = Part { base: 0, pre: &mut self.pre, vals: &mut self.vals, lifted: &mut self.lifted };
        for step in &p.late {
            match *step {
                Late::Scale(k) => scale(p, sign, &mut whole, k),
                Late::Update(u) => {
                    let (target, ea, eb) = p.upd[u];
                    let (ja, sa) = p.col[ea];
                    let (jb, sb) = p.col[eb];
                    let d = p.dims[p.order[p.owner[sa]]];
                    if let Some((t, w)) = pair(whole.pre, target, sb) {
                        update(t, &whole.vals[sa], (ea, p.dims[ja]), w, (eb, p.dims[jb]), d);
                    }
                }
                Late::Apply(u, at) => {
                    let (target, ea, eb) = p.upd[u];
                    dense::sub(&mut whole.pre[target], &self.cross[at], p.dims[p.col[ea].0], p.dims[p.col[eb].0]);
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
            dense::solve(&self.vals[p.diag[g]], d, self.sign[g], &mut x[o..o + d]);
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

    /// Notes that assembly is about to write slot `slot`'s block, keeping it as it is (once a slot between
    /// factorisations); only noted blocks are looked at for changes. Nothing while nothing is saved.
    pub(crate) fn touch(&mut self, slot: usize) {
        if self.saved
            && let Some(&b) = self.a.get(slot)
        {
            self.touched.push((slot, b));
        }
    }

    /// Re-factorises after the assembled matrix changed since the last saving `factor` or this, redoing only the
    /// columns on the changed blocks' paths to the root (every block that can have changed was noted by `touch`);
    /// the number redone, or `None` when nothing was saved. A
    /// redone column's blocks are made again from the matrix and every update into them, in a full factorisation's
    /// order and from the same numbers, so the result is a full factorisation's bit for bit.
    pub(crate) fn refactor(&mut self, p: &Pattern) -> Option<usize> {
        if !self.saved {
            return None;
        }
        self.mark.fill(false);
        for &(slot, old) in &self.touched {
            if self.a[slot] == old {
                continue;
            }
            let mut k = p.owner[slot];
            while k != usize::MAX && !self.mark[k] {
                self.mark[k] = true;
                k = p.parent[k];
            }
        }
        let mut redone = 0;
        let mut whole = Part { base: 0, pre: &mut self.pre, vals: &mut self.vals, lifted: &mut self.lifted };
        for k in 0..p.order.len() {
            if self.mark[k] {
                redo(p, &self.a, &self.sign, &mut whole, k);
                redone += 1;
            }
        }
        self.touched.clear();
        self.raised = self.lifted.iter().filter(|&&r| r).count();
        Some(redone)
    }
}

/// Slot `slot`'s block before its column is scaled: the matrix's, less every update into it in order. Every block
/// it reads belongs to a descendant's column, so lies in the part that owns `slot`.
fn gather(p: &Pattern, a: &[Block], part: &mut Part<'_>, slot: usize) {
    let b = part.base;
    let (Some(t), Some(src)) = (part.pre.get_mut(slot - b), a.get(slot)) else { return };
    *t = *src;
    for &(c, u) in &p.into[p.into_start[slot]..p.into_start[slot + 1]] {
        let (_, ea, eb) = p.upd[u];
        let (ja, sa) = p.col[ea];
        let (jb, sb) = p.col[eb];
        if let Some((t, w)) = pair(part.pre, slot - b, sb - b) {
            update(t, &part.vals[sa - b], (ea, p.dims[ja]), w, (eb, p.dims[jb]), p.dims[p.order[c]]);
        }
    }
}

/// A share's columns, right-looking within its slots; each update into a slot above them made into `out`, in order.
fn share_work(p: &Pattern, a: &[Block], sign: &[f64], share: &Share, part: &mut Part<'_>, out: &mut [Block]) {
    let b = part.base;
    part.pre.copy_from_slice(&a[b..share.end]);
    let mut next = 0;
    for &k in &share.columns {
        scale(p, sign, part, k);
        let d = p.dims[p.order[k]];
        for &(target, ea, eb) in &p.upd[p.upd_start[k]..p.upd_start[k + 1]] {
            let (ja, sa) = p.col[ea];
            let (jb, sb) = p.col[eb];
            if target >= share.end {
                if let Some(o) = out.get_mut(next) {
                    dense::abt(o, &part.vals[sa - b], p.dims[ja], &part.pre[sb - b], p.dims[jb], d);
                }
                next += 1;
            } else if let Some((t, w)) = pair(part.pre, target - b, sb - b) {
                update(t, &part.vals[sa - b], (ea, p.dims[ja]), w, (eb, p.dims[jb]), d);
            }
        }
    }
}

/// `t −= L_a W_bᵀ`, the update of column blocks `ea` and `eb` (rows `ra` and `rb`, column width `d`) into their
/// target: on and below the diagonal alone where the two are one block, so the target is a diagonal block.
#[inline]
fn update(t: &mut Block, l: &Block, (ea, ra): (usize, usize), w: &Block, (eb, rb): (usize, usize), d: usize) {
    if ea == eb {
        dense::sub_abt_lower(t, l, w, ra, d);
    } else {
        dense::sub_abt(t, l, ra, w, rb, d);
    }
}

/// Scales out column `k` from its blocks in the working matrix, every update into them applied.
fn scale(p: &Pattern, sign: &[f64], part: &mut Part<'_>, k: usize) {
    let g = p.order[k];
    let (d, s, b) = (p.dims[g], sign[g], part.base);
    let at = p.diag[g] - b;
    // Straight into `L`'s diagonal block: the factor writes and reads only its lower triangle, so whatever the
    // block held above it is never read.
    part.lifted[at] = dense::cholesky(&part.pre[at], d, s, FLOOR, &mut part.vals[at]);
    for &(j, slot) in &p.col[p.col_start[k]..p.col_start[k + 1]] {
        if let Some((out, l)) = pair(part.vals, slot - b, at) {
            dense::right_inverse(&part.pre[slot - b], p.dims[j], l, d, s, out);
        }
    }
}

/// Makes column `k` again from its blocks before scaling, gathered.
fn redo(p: &Pattern, a: &[Block], sign: &[f64], part: &mut Part<'_>, k: usize) {
    gather(p, a, part, p.diag[p.order[k]]);
    for &(_, slot) in &p.col[p.col_start[k]..p.col_start[k + 1]] {
        gather(p, a, part, slot);
    }
    scale(p, sign, part, k);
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
