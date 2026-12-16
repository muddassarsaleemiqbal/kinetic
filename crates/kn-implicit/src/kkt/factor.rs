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
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Factor {
    /// Every slot's block of the assembled matrix.
    #[serde(with = "kn_save::array::vec")]
    pub a: Vec<Block>,
    /// Whether the last factorisation kept what a partial re-factorisation needs.
    saved: bool,
    /// The blocks assembly is about to write since the last factorisation, each as it was: the only blocks that can
    /// have changed.
    #[serde(with = "kn_save::array::pairs")]
    touched: Vec<(usize, Block)>,
    /// Every slot's block of the factor: `Y = W L_kk⁻ᵀ` for a column slot (`W` its block before scaling, `L_kk` its
    /// column's diagonal Cholesky factor), the diagonal's Cholesky for a diagonal slot (§74). While the factorisation
    /// runs, a slot whose column is not yet scaled holds its working block instead: the assembled one less the updates
    /// so far, scaled in place when its column comes (§78).
    #[serde(with = "kn_save::array::vec")]
    vals: Vec<Block>,
    /// The products of the shares' updates into the top, made side by side and subtracted in order after.
    #[serde(with = "kn_save::array::vec")]
    cross: Vec<Block>,
    /// By position: whether a partial re-factorisation redoes it.
    mark: Vec<bool>,
    /// By slot: whether a diagonal slot's pivot was raised.
    lifted: Vec<bool>,
    /// Each group's sign: `+1` for a body (positive definite), `−1` for a row group (negative definite).
    pub sign: Vec<f64>,
    /// Pivots raised to the floor in the last factorisation.
    pub raised: usize,
    /// The last kept solve's right side and its forward half (`y`), by unknown ([`Factor::solve_kept`]).
    kept_rhs: Vec<f64>,
    kept_fwd: Vec<f64>,
    /// By position: whether its kept forward value is out of date, its column redone since the last kept solve.
    stale: Vec<bool>,
    /// Whether `kept_rhs` and `kept_fwd` belong to the factor as it stands, but for the columns `stale` holds.
    kept: bool,
}

/// The smallest pivot a diagonal block's Cholesky keeps.
const FLOOR: f64 = 1e-14;

/// The slots `base..` of the factor (with the working blocks of the columns not yet scaled) and the raised pivots,
/// which one thread owns.
struct Part<'a> {
    base: usize,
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
            cross: vec![[0.0; 36]; p.cross],
            mark: vec![false; p.order.len()],
            lifted: vec![false; p.slots],
            sign,
            raised: 0,
            kept_rhs: Vec::new(),
            kept_fwd: Vec::new(),
            stale: vec![false; p.order.len()],
            kept: false,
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
        self.kept = false;
        self.touched.clear();
        self.raised = self.lifted.iter().filter(|&&r| r).count();
    }

    /// The whole factorisation on this thread, column by column, each column's updates applied as it is scaled.
    /// Each block is copied from the assembled matrix at the step that first reads it ([`Pattern::fresh`]), not all
    /// before the first column: the same numbers in the same order, read while the block is about to be used (§73).
    fn right_looking(&mut self, p: &Pattern) {
        let lazy = p.fresh.len() == self.a.len() && p.fresh_start.len() == p.order.len() + 1;
        if !lazy {
            self.vals.clone_from(&self.a);
        }
        let mut whole = Part { base: 0, vals: &mut self.vals, lifted: &mut self.lifted };
        for k in 0..p.order.len() {
            if lazy {
                for &slot in &p.fresh[p.fresh_start[k]..p.fresh_start[k + 1]] {
                    whole.vals[slot] = self.a[slot];
                }
            }
            scale(p, &self.sign, &mut whole, k);
            let (d, s) = (p.dims[p.order[k]], self.sign[p.order[k]]);
            for &(target, a, b) in &p.upd[p.upd_start[k]..p.upd_start[k + 1]] {
                let (ja, sa) = p.col[a];
                let (jb, sb) = p.col[b];
                if let Some((t, ya, yb)) = three(whole.vals, target, sa, sb) {
                    update(t, (ya, yb), (a, p.dims[ja]), (b, p.dims[jb]), (d, s));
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
        let (mut vals, mut lifted) = (&mut self.vals[..], &mut self.lifted[..]);
        let mut cross = &mut self.cross[..];
        let (mut base, mut cross_base) = (0, 0);
        for share in &p.shares {
            let len = share.end - base;
            let (hv, tv) = vals.split_at_mut(len);
            let (hl, tl) = lifted.split_at_mut(len);
            let (hc, tc) = cross.split_at_mut(share.cross_end - cross_base);
            parts.push((share, Part { base, vals: hv, lifted: hl }, hc));
            (vals, lifted, cross, base, cross_base) = (tv, tl, tc, share.end, share.cross_end);
        }
        vals.copy_from_slice(&a[base..]);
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
        let mut whole = Part { base: 0, vals: &mut self.vals, lifted: &mut self.lifted };
        for step in &p.late {
            match *step {
                Late::Scale(k) => scale(p, sign, &mut whole, k),
                Late::Update(u) => {
                    let (target, ea, eb) = p.upd[u];
                    let (ja, sa) = p.col[ea];
                    let (jb, sb) = p.col[eb];
                    let g = p.order[p.owner[sa]];
                    if let Some((t, ya, yb)) = three(whole.vals, target, sa, sb) {
                        update(t, (ya, yb), (ea, p.dims[ja]), (eb, p.dims[jb]), (p.dims[g], sign[g]));
                    }
                }
                Late::Apply(u, at) => {
                    let (target, ea, eb) = p.upd[u];
                    dense::sub(&mut whole.vals[target], &self.cross[at], p.dims[p.col[ea].0], p.dims[p.col[eb].0]);
                }
            }
        }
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

    /// The forward half over every column: `y_k = L_kk⁻¹ (b_k − Σ M_kc y_c)`, each column's values pushed down
    /// into the later rows as it is done.
    fn forward_all(&self, p: &Pattern, x: &mut [f64]) {
        let mut tmp = [0.0; 6];
        for (k, &g) in p.order.iter().enumerate() {
            let (o, d, s) = (p.offset[g], p.dims[g], self.sign[g]);
            dense::forward(&self.vals[p.diag[g]], d, &mut x[o..o + d]);
            for (t, &v) in tmp[..d].iter_mut().zip(&x[o..o + d]) {
                *t = s * v;
            }
            for &(j, slot) in &p.col[p.col_start[k]..p.col_start[k + 1]] {
                let (oj, dj) = (p.offset[j], p.dims[j]);
                dense::sub_ax(&mut x[oj..oj + dj], &self.vals[slot], dj, d, &tmp[..d]);
            }
        }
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
            for &(c, slot) in &p.row[p.row_start[k]..p.row_start[k + 1]] {
                let gc = p.order[c];
                let (oc, dc, sc) = (p.offset[gc], p.dims[gc], self.sign[gc]);
                for (t, &v) in tmp[..dc].iter_mut().zip(&self.kept_fwd[oc..oc + dc]) {
                    *t = sc * v;
                }
                dense::sub_ax(&mut x[o..o + d], &self.vals[slot], d, dc, &tmp[..dc]);
            }
            dense::forward(&self.vals[p.diag[g]], d, &mut x[o..o + d]);
            self.kept_fwd[o..o + d].copy_from_slice(&x[o..o + d]);
        }
    }

    /// The back half over every column: `x_k = L_kk⁻ᵀ s_k (y_k − Σ Y_jkᵀ x_j)`.
    fn backward_all(&self, p: &Pattern, x: &mut [f64]) {
        let mut tmp = [0.0; 6];
        for (k, &g) in p.order.iter().enumerate().rev() {
            let (o, d, s) = (p.offset[g], p.dims[g], self.sign[g]);
            tmp[..d].copy_from_slice(&x[o..o + d]);
            for &(j, slot) in &p.col[p.col_start[k]..p.col_start[k + 1]] {
                let (oj, dj) = (p.offset[j], p.dims[j]);
                dense::sub_atx(&mut tmp[..d], &self.vals[slot], dj, d, &x[oj..oj + dj]);
            }
            for t in &mut tmp[..d] {
                *t *= s;
            }
            dense::backward(&self.vals[p.diag[g]], d, &mut tmp[..d]);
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
        let mut whole = Part { base: 0, vals: &mut self.vals, lifted: &mut self.lifted };
        for k in 0..p.order.len() {
            if self.mark[k] {
                redo(p, &self.a, &self.sign, &mut whole, k);
                redone += 1;
                if let Some(s) = self.stale.get_mut(k) {
                    *s = true;
                }
            }
        }
        self.touched.clear();
        self.raised = self.lifted.iter().filter(|&&r| r).count();
        Some(redone)
    }
}

/// Slot `slot`'s block before its column is scaled: the matrix's, less every update into it in order. Every block
/// it reads belongs to a descendant's column, so lies in the part that owns `slot`.
fn gather(p: &Pattern, a: &[Block], sign: &[f64], part: &mut Part<'_>, slot: usize) {
    let b = part.base;
    let (Some(t), Some(src)) = (part.vals.get_mut(slot - b), a.get(slot)) else { return };
    *t = *src;
    for &(c, u) in &p.into[p.into_start[slot]..p.into_start[slot + 1]] {
        let (_, ea, eb) = p.upd[u];
        let (ja, sa) = p.col[ea];
        let (jb, sb) = p.col[eb];
        let g = p.order[c];
        if let Some((t, ya, yb)) = three(part.vals, slot - b, sa - b, sb - b) {
            update(t, (ya, yb), (ea, p.dims[ja]), (eb, p.dims[jb]), (p.dims[g], sign[g]));
        }
    }
}

/// A share's columns, right-looking within its slots; each update into a slot above them made into `out`, in order.
fn share_work(p: &Pattern, a: &[Block], sign: &[f64], share: &Share, part: &mut Part<'_>, out: &mut [Block]) {
    let b = part.base;
    part.vals.copy_from_slice(&a[b..share.end]);
    let mut next = 0;
    for &k in &share.columns {
        scale(p, sign, part, k);
        let (d, s) = (p.dims[p.order[k]], sign[p.order[k]]);
        for &(target, ea, eb) in &p.upd[p.upd_start[k]..p.upd_start[k + 1]] {
            let (ja, sa) = p.col[ea];
            let (jb, sb) = p.col[eb];
            if target >= share.end {
                if let Some(o) = out.get_mut(next) {
                    dense::abt(o, &part.vals[sa - b], p.dims[ja], &part.vals[sb - b], p.dims[jb], d, s);
                }
                next += 1;
            } else if let Some((t, ya, yb)) = three(part.vals, target - b, sa - b, sb - b) {
                update(t, (ya, yb), (ea, p.dims[ja]), (eb, p.dims[jb]), (d, s));
            }
        }
    }
}

/// `t −= s Y_a Y_bᵀ`, the update of column blocks `ea` and `eb` (rows `ra` and `rb`, column width `d`, the
/// column's sign `s`) into their target: on and below the diagonal alone where the two are one block, so the target
/// is a diagonal block. With `Y = W L_kk⁻ᵀ` and the pivot block `D = s L_kk L_kkᵀ`, `s Y_a Y_bᵀ = W_a D⁻¹ W_bᵀ`, the
/// Schur complement's update (George and Liu, 1981, §5.2).
#[inline]
fn update(
    t: &mut Block,
    (ya, yb): (&Block, &Block),
    (ea, ra): (usize, usize),
    (eb, rb): (usize, usize),
    (d, s): (usize, f64),
) {
    if ea == eb {
        dense::sub_abt_lower(t, ya, yb, ra, d, s);
    } else {
        dense::sub_abt(t, ya, ra, yb, rb, d, s);
    }
}

/// Scales out column `k` in place from its working blocks, every update into them applied.
fn scale(p: &Pattern, sign: &[f64], part: &mut Part<'_>, k: usize) {
    let g = p.order[k];
    let (d, s, b) = (p.dims[g], sign[g], part.base);
    let at = p.diag[g] - b;
    // The factor writes and reads only the diagonal block's lower triangle (and its pivots' reciprocals where nothing
    // else is read), so whatever the block held above it is never read.
    part.lifted[at] = dense::cholesky_in_place(&mut part.vals[at], d, s, FLOOR);
    for &(j, slot) in &p.col[p.col_start[k]..p.col_start[k + 1]] {
        if let Some((out, l)) = pair(part.vals, slot - b, at) {
            dense::right_solve_in_place(out, p.dims[j], l, d);
        }
    }
}

/// Makes column `k` again from its blocks before scaling, gathered.
fn redo(p: &Pattern, a: &[Block], sign: &[f64], part: &mut Part<'_>, k: usize) {
    gather(p, a, sign, part, p.diag[p.order[k]]);
    for &(_, slot) in &p.col[p.col_start[k]..p.col_start[k + 1]] {
        gather(p, a, sign, part, slot);
    }
    scale(p, sign, part, k);
}

/// A target block to update and two blocks to read (maybe the same one), all different from the target, from one
/// slice; `None` if either is the target (the pattern never asks for that: an update's target is in a later column
/// than the blocks it reads).
fn three(v: &mut [Block], target: usize, a: usize, b: usize) -> Option<(&mut Block, &Block, &Block)> {
    if a == target || b == target {
        return None;
    }
    let (lo, hi) = v.split_at_mut(target);
    let (t, rest) = hi.split_first_mut()?;
    let at = |i: usize| if i < target { lo.get(i) } else { rest.get(i - target - 1) };
    Some((t, at(a)?, at(b)?))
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
