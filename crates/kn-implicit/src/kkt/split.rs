//! Splitting the factorisation across threads: whole subtrees of the elimination tree, packed into shares of about
//! equal work, each share's slots renumbered to lie together so a thread can own them alone. A column's
//! factorisation reads only its own subtree (every update into it comes from a descendant: Liu, "The role of
//! elimination trees in sparse factorization", SIAM J. Matrix Anal. Appl. 11(1), 1990), so the shares run side by side
//! and the columns above them (the top) after, one by one. The positions, and so every sum and its order, stay as
//! they were.
#![expect(
    clippy::indexing_slicing,
    reason = "spike: every position and slot index comes from the pattern built once over these same arrays"
)]

use super::Pattern;

/// A step of the top's factorisation, in elimination order.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) enum Late {
    /// Scale out the top column at this position.
    Scale(usize),
    /// Apply this update (an index in `upd`), made by a top column, into a top slot.
    Update(usize),
    /// Subtract a product a share made (update `0`, product `1` in the factor's buffer) from a top slot.
    Apply(usize, usize),
}

/// Work a thread can do alone: whole subtrees, their columns in elimination order, their slots ending at `end`, their
/// unknowns at `unknowns` and the products of their updates into the top at `cross_end` (each starting at the share
/// before's end).
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Share {
    pub columns: Vec<usize>,
    pub end: usize,
    pub unknowns: usize,
    pub cross_end: usize,
}

impl Pattern {
    /// A column's work, as multiply-adds: its Cholesky, its scaling and its updates.
    fn work(&self, k: usize) -> f64 {
        let size = |g: usize| f64::from(u32::try_from(self.dims[g]).unwrap_or(u32::MAX));
        let d = size(self.order[k]);
        let mut w = d * d * d;
        for &(j, _) in &self.col[self.col_start[k]..self.col_start[k + 1]] {
            w += size(j) * d * d;
        }
        for &(_, a, b) in &self.upd[self.upd_start[k]..self.upd_start[k + 1]] {
            w += size(self.col[a].0) * size(self.col[b].0) * d;
        }
        w
    }

    /// Splits the factorisation into `shares` shares (none for fewer than two), renumbering the slots so that each
    /// share's lie together, in order, and the top's after them.
    pub(crate) fn split(&mut self, shares: usize) {
        self.shares.clear();
        self.late.clear();
        let n = self.order.len();
        if shares < 2 || n == 0 {
            return;
        }
        let w: Vec<f64> = (0..n).map(|k| self.work(k)).collect();
        let mut sub = w.clone();
        let mut children = vec![Vec::new(); n];
        // A parent is always a later position, so one pass in order sums every subtree.
        for k in 0..n {
            let parent = self.parent[k];
            if parent < n {
                sub[parent] += sub[k];
                children[parent].push(k);
            }
        }
        let total: f64 = w.iter().sum();
        let count = f64::from(u32::try_from(shares).unwrap_or(u32::MAX));
        // Subtrees of at most an eighth of a share's work, so they pack evenly.
        let cap = total / (count * 8.0);
        let mut in_top = vec![false; n];
        let mut roots = Vec::new();
        let mut stack: Vec<usize> = (0..n).filter(|&k| self.parent[k] >= n).collect();
        while let Some(k) = stack.pop() {
            if sub[k] <= cap {
                roots.push(k);
            } else {
                in_top[k] = true;
                stack.extend(children[k].iter().copied());
            }
        }
        // Largest subtree first into the lightest share (ties to the lower index, so the split is the same each time).
        roots.sort_by(|&a, &b| sub[b].total_cmp(&sub[a]).then(a.cmp(&b)));
        let mut bins: Vec<(f64, Vec<usize>)> = vec![(0.0, Vec::new()); shares];
        for r in roots {
            let lightest = (0..shares).min_by(|&a, &b| bins[a].0.total_cmp(&bins[b].0).then(a.cmp(&b))).unwrap_or(0);
            bins[lightest].0 += sub[r];
            bins[lightest].1.push(r);
        }
        let mut columns_of: Vec<Vec<usize>> = Vec::new();
        for (_, rs) in bins.into_iter().filter(|(_, rs)| !rs.is_empty()) {
            let mut cols = Vec::new();
            let mut stack = rs;
            while let Some(k) = stack.pop() {
                cols.push(k);
                stack.extend(children[k].iter().copied());
            }
            cols.sort_unstable();
            columns_of.push(cols);
        }
        let top: Vec<usize> = (0..n).filter(|&k| in_top[k]).collect();
        self.renumber(&columns_of, &top);
        self.schedule(&in_top);
    }

    /// The products each share makes for the top, in the order it makes them, and the top's steps.
    fn schedule(&mut self, in_top: &[bool]) {
        let into_top = |p: &Self, u: usize| in_top.get(p.owner[p.upd[u].0]).copied().unwrap_or(false);
        let mut buf = vec![usize::MAX; self.upd.len()];
        let mut next = 0;
        for i in 0..self.shares.len() {
            for &k in &self.shares[i].columns {
                let (u0, u1) = (self.upd_start[k], self.upd_start[k + 1]);
                for (u, at) in buf.iter_mut().enumerate().take(u1).skip(u0) {
                    if into_top(self, u) {
                        *at = next;
                        next += 1;
                    }
                }
            }
            self.shares[i].cross_end = next;
        }
        self.cross = next;
        for (k, &is_top) in in_top.iter().enumerate() {
            if is_top {
                self.late.push(Late::Scale(k));
            }
            let (u0, u1) = (self.upd_start[k], self.upd_start[k + 1]);
            for (u, &at) in buf.iter().enumerate().take(u1).skip(u0) {
                if into_top(self, u) {
                    self.late.push(if is_top { Late::Update(u) } else { Late::Apply(u, at) });
                }
            }
        }
    }

    /// Renumbers the slots: each share's columns' slots in turn (a column's diagonal, then its entries), then the
    /// top's, and the unknowns the same way; and records each share's range.
    fn renumber(&mut self, shares: &[Vec<usize>], top: &[usize]) {
        let mut perm = vec![usize::MAX; self.slots];
        let (mut next, mut unknowns) = (0, 0);
        let mut place = |p: &mut Self, k: usize, perm: &mut [usize], next: &mut usize| {
            let g = p.order[k];
            p.offset[g] = unknowns;
            unknowns += p.dims[g];
            perm[p.diag[g]] = *next;
            *next += 1;
            for &(_, slot) in &p.col[p.col_start[k]..p.col_start[k + 1]] {
                perm[slot] = *next;
                *next += 1;
            }
            unknowns
        };
        for cols in shares {
            let mut last = 0;
            for &k in cols {
                last = place(self, k, &mut perm, &mut next);
            }
            self.shares.push(Share { columns: cols.clone(), end: next, unknowns: last, cross_end: 0 });
        }
        for &k in top {
            place(self, k, &mut perm, &mut next);
        }
        self.top = top.to_vec();
        let map = |s: usize| perm.get(s).copied().unwrap_or(usize::MAX);
        for d in &mut self.diag {
            *d = map(*d);
        }
        for e in &mut self.col {
            e.1 = map(e.1);
        }
        for u in &mut self.upd {
            u.0 = map(u.0);
        }
        for e in &mut self.edge {
            e.0 = map(e.0);
        }
        let mut owner = vec![usize::MAX; self.slots];
        for (old, &k) in self.owner.iter().enumerate() {
            if let Some(o) = owner.get_mut(map(old)) {
                *o = k;
            }
        }
        self.owner = owner;
        self.index_updates();
    }
}
