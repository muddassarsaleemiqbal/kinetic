//! The order and the pattern of the factor, found once while the bodies and row groups stay the same: a minimum
//! degree order on the graph of groups (`kn-sparse`), then a symbolic elimination that records where each block of
//! the factor lives and every update a column makes.

use std::collections::{BTreeMap, BTreeSet};

use super::split::{Late, Share};

/// A column as the solves and the factorisation go through it: its unknowns and its diagonal block's slot.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Column {
    /// Its group, the first of its unknowns, how many, and its diagonal's slot.
    pub group: u32,
    pub offset: u32,
    pub dims: u32,
    pub diag: u32,
}

/// A block below the diagonal with where its other unknowns are: the row's for a column's block, the column's for a
/// row's.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Below {
    /// The first of those unknowns, how many, and the block's slot.
    pub offset: u32,
    pub dims: u32,
    pub slot: u32,
}

/// An update with all it needs beside it: `T −= s Y_a Y_bᵀ`.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Update {
    /// The slots of `T`, `Y_a` and `Y_b`.
    pub target: u32,
    pub a: u32,
    pub b: u32,
    /// The rows of `Y_b`.
    pub rb: u8,
}

/// Where every block of the factor lives, and what each column updates.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Pattern {
    /// Each group's size (6 for a body, its rows for a row group), by group.
    pub dims: Vec<usize>,
    /// Each group's first unknown, by group: a share's come together, the shares' in turn, and the top's last.
    pub offset: Vec<usize>,
    /// The groups in elimination order.
    pub order: Vec<usize>,
    /// Each group's diagonal block's slot, by group.
    pub diag: Vec<usize>,
    /// By position: where its column's entries start in `col`.
    pub col_start: Vec<usize>,
    /// Column entries: (later group, slot of its block `L[later, this]`).
    pub col: Vec<(usize, usize)>,
    /// By position: where its updates start in `upd`.
    pub upd_start: Vec<usize>,
    /// Updates: (target slot, entry `a`, entry `b`) with `a` eliminated no earlier than `b`: `T −= s Y_a Y_bᵀ`.
    pub upd: Vec<(usize, usize, usize)>,
    /// Slots in all.
    pub slots: usize,
    /// For each original edge (row group, body) as given: its slot and whether the numbers there lie as `Gᵀ`'s do, a column
    /// block's lying column by column (`dense`).
    pub edge: Vec<(usize, bool)>,
    /// Unknowns in all.
    pub unknowns: usize,
    /// By position: its parent in the elimination tree (the first later position its column reaches), or
    /// `usize::MAX` for a root. Every later position a column updates is an ancestor (Liu, "The role of elimination
    /// trees in sparse factorization", SIAM J. Matrix Anal. Appl. 11(1), 1990).
    pub parent: Vec<usize>,
    /// By slot: the position whose column it belongs to.
    pub owner: Vec<usize>,
    /// By slot: where the updates into it start in `into`.
    pub into_start: Vec<usize>,
    /// The updates by target slot, each as (position that makes it, its index in `upd`), in the order a full
    /// factorisation applies them.
    pub into: Vec<(usize, usize)>,
    /// By position: where the slots first used at its step start in `fresh`.
    pub fresh_start: Vec<usize>,
    /// The slots by the position whose step first uses them in a whole right-looking factorisation: the first that
    /// updates them, or their own column's if none does. Each is copied from the assembled matrix at that step, while
    /// it is about to be read, not all together before the first column (§73).
    pub fresh: Vec<usize>,
    /// Whole subtrees that threads factorise side by side (empty for one thread), slots renumbered to lie together.
    pub shares: Vec<Share>,
    /// The positions of the columns above every share, in elimination order.
    pub top: Vec<usize>,
    /// The top's factorisation after the shares': each top column's scaling and every update into a top slot, from
    /// a share's column or the top's, in a whole factorisation's order.
    pub late: Vec<Late>,
    /// Products the shares make for the top, in all.
    pub cross: usize,
    /// By position: where the blocks in its row start in `row`.
    pub row_start: Vec<usize>,
    /// The column blocks by the position of their row, each as (position of its column, its slot), the columns in
    /// elimination order: the order in which a forward solve subtracts them from that row's unknowns.
    pub row: Vec<(usize, usize)>,
    /// The columns by position, `col` and `upd` in their own order, and `row` in its own, each with the sizes and places
    /// its use looks up laid beside it: the solves and the factorisation read these, a few numbers a block.
    pub columns: Vec<Column>,
    pub below: Vec<Below>,
    pub updates: Vec<Update>,
    pub left: Vec<Below>,
    /// Off-diagonal slots by (later position, earlier position), before any split renumbers them.
    slot_of: BTreeMap<(usize, usize), usize>,
}

impl Pattern {
    /// The pattern of groups of sizes `dims` joined by `edges` (row group, body).
    pub(crate) fn new(dims: Vec<usize>, edges: &[(usize, usize)]) -> Self {
        let n = dims.len();
        let order = kn_sparse::minimum_degree(n, edges);
        let mut pos = vec![0_usize; n];
        for (k, &g) in order.iter().enumerate() {
            if let Some(p) = pos.get_mut(g) {
                *p = k;
            }
        }
        let at = |g: usize| pos.get(g).copied().unwrap_or(0);
        let mut adj: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); n];
        for &(a, b) in edges {
            let (pa, pb) = (at(a), at(b));
            if let Some(s) = adj.get_mut(pa) {
                s.insert(pb);
            }
            if let Some(s) = adj.get_mut(pb) {
                s.insert(pa);
            }
        }
        // Symbolic elimination in position space: the later neighbours of each position, filled.
        let mut later: Vec<Vec<usize>> = Vec::with_capacity(n);
        for k in 0..n {
            let mine: Vec<usize> = adj.get(k).map(|s| s.range(k + 1..).copied().collect()).unwrap_or_default();
            for (i, &a) in mine.iter().enumerate() {
                for &b in mine.iter().skip(i + 1) {
                    if let Some(s) = adj.get_mut(a) {
                        s.insert(b);
                    }
                    if let Some(s) = adj.get_mut(b) {
                        s.insert(a);
                    }
                }
            }
            later.push(mine);
        }
        let mut p = Self { dims, order, ..Self::default() };
        p.lay_out(&later, n);
        p.find_edges(edges, &pos);
        p.parent = later.iter().map(|mine| mine.first().copied().unwrap_or(usize::MAX)).collect();
        p.owner = pos.clone();
        for k in 0..n {
            let len = p.col_start.get(k + 1).copied().unwrap_or(0) - p.col_start.get(k).copied().unwrap_or(0);
            p.owner.extend(core::iter::repeat_n(k, len));
        }
        p.index_updates();
        p
    }

    /// Slots, columns and updates from each position's later neighbours.
    fn lay_out(&mut self, later: &[Vec<usize>], n: usize) {
        let group = |k: usize| self.order.get(k).copied().unwrap_or(0);
        // Diagonal slots first, by group.
        self.diag = (0..n).collect();
        let mut slot_of: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        let mut next = n;
        self.col_start = Vec::with_capacity(n + 1);
        for (k, mine) in later.iter().enumerate() {
            self.col_start.push(self.col.len());
            for &j in mine {
                slot_of.insert((j, k), next);
                self.col.push((group(j), next));
                next += 1;
            }
        }
        self.col_start.push(self.col.len());
        self.slots = next;
        self.upd_start = Vec::with_capacity(n + 1);
        for (k, mine) in later.iter().enumerate() {
            self.upd_start.push(self.upd.len());
            let start = self.col_start.get(k).copied().unwrap_or(0);
            for (ia, &ja) in mine.iter().enumerate() {
                for (ib, &jb) in mine.iter().enumerate().take(ia + 1) {
                    let target =
                        if ia == ib { group(ja) } else { slot_of.get(&(ja, jb)).copied().unwrap_or(usize::MAX) };
                    self.upd.push((target, start + ia, start + ib));
                }
            }
        }
        self.upd_start.push(self.upd.len());
        self.offset = Vec::with_capacity(n);
        let mut o = 0;
        for &d in &self.dims {
            self.offset.push(o);
            o += d;
        }
        self.unknowns = o;
        self.slot_of = slot_of;
    }

    /// Each original edge's slot, and whether the block stored there is the transpose of the group's rows.
    fn find_edges(&mut self, edges: &[(usize, usize)], pos: &[usize]) {
        let at = |g: usize| pos.get(g).copied().unwrap_or(0);
        self.edge = edges
            .iter()
            .map(|&(r, b)| {
                let (pr, pb) = (at(r), at(b));
                if pr > pb {
                    (self.slot_of.get(&(pr, pb)).copied().unwrap_or(usize::MAX), true)
                } else {
                    (self.slot_of.get(&(pb, pr)).copied().unwrap_or(usize::MAX), false)
                }
            })
            .collect();
    }

    /// The updates by target slot, keeping each slot's order.
    pub(super) fn index_updates(&mut self) {
        let mut count = vec![0_usize; self.slots + 1];
        for &(target, _, _) in &self.upd {
            if let Some(c) = count.get_mut(target + 1) {
                *c += 1;
            }
        }
        for i in 1..count.len() {
            let before = count.get(i - 1).copied().unwrap_or(0);
            if let Some(c) = count.get_mut(i) {
                *c += before;
            }
        }
        self.into_start.clone_from(&count);
        self.into = vec![(0, 0); self.upd.len()];
        for k in 0..self.order.len() {
            let (u0, u1) =
                (self.upd_start.get(k).copied().unwrap_or(0), self.upd_start.get(k + 1).copied().unwrap_or(0));
            for u in u0..u1 {
                let Some(&(target, _, _)) = self.upd.get(u) else { continue };
                let Some(next) = count.get_mut(target) else { continue };
                if let Some(e) = self.into.get_mut(*next) {
                    *e = (k, u);
                }
                *next += 1;
            }
        }
        self.index_fresh();
        self.index_rows();
        self.lay_beside();
    }

    /// Lays each column's, block's and update's sizes and places beside it.
    fn lay_beside(&mut self) {
        let of = |v: &[usize], i: usize| v.get(i).copied().unwrap_or(0);
        let narrow = |x: usize| u32::try_from(x).unwrap_or(u32::MAX);
        let unknowns = |g: usize| (narrow(of(&self.offset, g)), narrow(of(&self.dims, g)));
        let below = |g: usize, slot: usize| {
            let (offset, dims) = unknowns(g);
            Below { offset, dims, slot: narrow(slot) }
        };
        self.columns = self
            .order
            .iter()
            .map(|&g| {
                let (offset, dims) = unknowns(g);
                Column { group: narrow(g), offset, dims, diag: narrow(of(&self.diag, g)) }
            })
            .collect();
        self.below = self.col.iter().map(|&(g, slot)| below(g, slot)).collect();
        self.left = self.row.iter().map(|&(k, slot)| below(of(&self.order, k), slot)).collect();
        let entry = |e: usize| {
            let (g, slot) = self.col.get(e).copied().unwrap_or_default();
            (narrow(slot), u8::try_from(of(&self.dims, g)).unwrap_or(0))
        };
        self.updates = self
            .upd
            .iter()
            .map(|&(target, a, b)| {
                let ((a, _), (b, rb)) = (entry(a), entry(b));
                Update { target: narrow(target), a, b, rb }
            })
            .collect();
    }

    /// The column blocks by their row's position ([`Pattern::row`]).
    fn index_rows(&mut self) {
        let n = self.order.len();
        let row_of = |j: usize| self.diag.get(j).and_then(|&d| self.owner.get(d)).copied().unwrap_or(0);
        let mut count = vec![0_usize; n + 1];
        for &(j, _) in &self.col {
            if let Some(c) = count.get_mut(row_of(j) + 1) {
                *c += 1;
            }
        }
        for i in 1..count.len() {
            let before = count.get(i - 1).copied().unwrap_or(0);
            if let Some(c) = count.get_mut(i) {
                *c += before;
            }
        }
        self.row_start.clone_from(&count);
        let mut row = vec![(0, 0); self.col.len()];
        for k in 0..n {
            let (c0, c1) =
                (self.col_start.get(k).copied().unwrap_or(0), self.col_start.get(k + 1).copied().unwrap_or(0));
            for &(j, slot) in self.col.get(c0..c1).unwrap_or_default() {
                let Some(next) = count.get_mut(row_of(j)) else { continue };
                if let Some(e) = row.get_mut(*next) {
                    *e = (k, slot);
                }
                *next += 1;
            }
        }
        self.row = row;
    }

    /// Each slot by the position whose step first uses it ([`Pattern::fresh`]).
    fn index_fresh(&mut self) {
        let n = self.order.len();
        let first = |slot: usize| {
            let start = self.into_start.get(slot).copied().unwrap_or(0);
            let end = self.into_start.get(slot + 1).copied().unwrap_or(0);
            let own = self.owner.get(slot).copied().unwrap_or(0);
            if start < end { self.into.get(start).map_or(own, |&(k, _)| k.min(own)) } else { own }
        };
        let at: Vec<usize> = (0..self.slots).map(first).collect();
        let mut count = vec![0_usize; n + 1];
        for &k in &at {
            if let Some(c) = count.get_mut(k + 1) {
                *c += 1;
            }
        }
        for i in 1..count.len() {
            let before = count.get(i - 1).copied().unwrap_or(0);
            if let Some(c) = count.get_mut(i) {
                *c += before;
            }
        }
        self.fresh_start.clone_from(&count);
        self.fresh = vec![0; self.slots];
        for (slot, &k) in at.iter().enumerate() {
            let Some(next) = count.get_mut(k) else { continue };
            if let Some(e) = self.fresh.get_mut(*next) {
                *e = slot;
            }
            *next += 1;
        }
    }
}
