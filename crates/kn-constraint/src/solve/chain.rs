//! The chain cursor (spike `train`, decisions §34): a cluster's read at its handle and its push carried from the last cluster's handle when
//! the next handle is its child or its parent, so a sweep along a chain of wagons pays one step a wagon, not a walk
//! to the root and back. Exact, by linearity of the impulse response (`kn-articulation`, `sparse.rs`, `cluster.rs`):
//!
//! - the clusters' pushes are deferred, so the tree's pending sums stay as they were; the deferred impulses go up
//!   in one multi-source push when the chain ends ([`Part::chain_commit`]);
//! - **down** (the next handle `k` a child of the cursor `c`, with no deferred impulse in `k`'s subtree): every
//!   impulse so far reaches `k` through `c` alone, so `k`'s whole change is the outward step from `c`'s,
//!   `X dv_c + S D⁻¹ (pending_u_k − Uᵀ X dv_c)`, `dv_c` the cursor's whole change, the cluster's own included;
//! - **up** (the next handle `p` the cursor's parent, every deferred impulse in the cursor's subtree): they reach
//!   `p` and everything outside the cursor's subtree as one impulse at the cursor, `F`, passed up as `X P_c F`; so
//!   `p`'s change is its pending one (from the path walked once when the chain began) plus `Ω_p X P_c F`.
//!
//! Anything else (a handle elsewhere, the same handle again, a row read the general way, the blocks, the flush)
//! commits the chain first. The rows' order is unchanged: the same Gauss-Seidel, to rounding.

use kn_articulation::Source;
use kn_body::Sv;

use crate::part::Part;

/// Where the deferred impulses are relative to the cursor.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Way {
    /// No chain.
    #[default]
    Idle,
    /// Every deferred impulse is in the cursor's subtree; the pending path from the root to the cursor is kept.
    Up,
    /// Deferred impulses may lie outside the cursor's subtree, none below a child of it that is not marked.
    Down,
}

/// The chain's state for one pass.
#[derive(Default)]
pub(crate) struct Chain {
    way: Way,
    tree: usize,
    cursor: usize,
    /// The cursor's whole velocity change: pending and deferred.
    dv: Sv,
    /// Up: the deferred impulses as one impulse at the cursor.
    f: Sv,
    /// Up: the pending changes along the path from the root to the cursor, root first.
    path: Vec<(usize, Sv)>,
    /// The deferred impulses.
    deferred: Vec<Source>,
    /// Links with a deferred impulse in their subtree (a source, or a cursor left going up), and the list to clear.
    marked: Vec<bool>,
    marks: Vec<usize>,
}

impl Chain {
    fn mark(&mut self, link: usize) {
        if let Some(m) = self.marked.get_mut(link)
            && !*m
        {
            *m = true;
            self.marks.push(link);
        }
    }

    fn is_marked(&self, link: usize) -> bool {
        self.marked.get(link).copied().unwrap_or(true)
    }
}

impl Part<'_> {
    /// The whole velocity change at `handle` of `tree` for a cluster starting there: carried along the chain if it
    /// can be, else read the general way (a walk from the root), starting a chain.
    pub(super) fn chain_read(&mut self, tree: usize, handle: usize) -> Sv {
        let chain = &self.chain;
        if chain.way != Way::Idle && chain.tree == tree {
            let Some(t) = self.trees.get(tree) else { return Sv::ZERO };
            let (cursor, parent_of_cursor) = (chain.cursor, t.parent_link(chain.cursor));
            if t.parent_link(handle) == Some(cursor) && !chain.is_marked(handle) {
                let dv = t.child_change(handle, chain.dv, t.pending_u_of(handle));
                kn_math::profile::count("chain: down", 1);
                let chain = &mut self.chain;
                chain.way = Way::Down;
                chain.path.clear();
                chain.cursor = handle;
                chain.dv = dv;
                return dv;
            }
            if chain.way == Way::Up && parent_of_cursor == Some(handle) {
                let f = t.transmit(cursor, chain.f);
                let chain = &mut self.chain;
                chain.path.pop();
                if let Some(&(link, pending)) = chain.path.last()
                    && link == handle
                {
                    let dv = pending + t.omega_mul(handle, f);
                    kn_math::profile::count("chain: up", 1);
                    chain.mark(cursor);
                    chain.cursor = handle;
                    chain.f = f;
                    chain.dv = dv;
                    return dv;
                }
            }
        }
        self.chain_commit();
        let Some(t) = self.trees.get_mut(tree) else { return Sv::ZERO };
        let n = t.links.len();
        let chain = &mut self.chain;
        t.pending_path(handle, &mut chain.path);
        kn_math::profile::count("chain: fresh walk links", u64::try_from(chain.path.len()).unwrap_or(0));
        let dv = chain.path.last().map_or(Sv::ZERO, |p| p.1);
        chain.marked.clear();
        chain.marked.resize(n, false);
        chain.way = Way::Up;
        chain.tree = tree;
        chain.cursor = handle;
        chain.dv = dv;
        chain.f = Sv::ZERO;
        dv
    }

    /// Whether link `link` of `tree` has impulses the chain deferred in its subtree (a source, or a cursor it left
    /// going up): its own joint's share of them is in no pending sum, so a cluster may read it only as its handle,
    /// through the chain's whole change (the round 18 review, finding 1).
    pub(super) fn holds_deferred(&self, tree: usize, link: usize) -> bool {
        self.chain.way != Way::Idle && self.chain.tree == tree && self.chain.is_marked(link)
    }

    /// A cluster at `handle` ends: its impulses `sources` (at the handle and its children) and its own change at the
    /// handle, `delta`, effective impulse there `at_h`; deferred along the chain, or pushed the general way.
    pub(super) fn chain_push(&mut self, tree: usize, handle: usize, delta: Sv, at_h: Sv, sources: &[Source]) {
        if self.chain.way == Way::Idle || self.chain.tree != tree {
            if let Some(t) = self.trees.get_mut(tree) {
                t.push_impulse(sources);
            }
            return;
        }
        let chain = &mut self.chain;
        if chain.cursor != handle {
            // Not this chain's cluster: cannot happen (every cluster reads its handle through the chain first).
            self.chain_commit();
            if let Some(t) = self.trees.get_mut(tree) {
                t.push_impulse(sources);
            }
            return;
        }
        chain.dv += delta;
        chain.f += at_h;
        for s in sources {
            let (Source::Link(link, _) | Source::Joint(link, _)) = *s;
            chain.mark(link);
            chain.deferred.push(*s);
        }
    }

    /// Pushes the chain's deferred impulses up its tree, in one push, and ends it.
    pub(crate) fn chain_commit(&mut self) {
        let chain = &mut self.chain;
        if chain.way == Way::Idle {
            return;
        }
        chain.way = Way::Idle;
        for &m in &chain.marks {
            if let Some(slot) = chain.marked.get_mut(m) {
                *slot = false;
            }
        }
        chain.marks.clear();
        chain.path.clear();
        let deferred = core::mem::take(&mut chain.deferred);
        kn_math::profile::count("chain: committed sources", u64::try_from(deferred.len()).unwrap_or(0));
        if !deferred.is_empty()
            && let Some(t) = self.trees.get_mut(self.chain.tree)
        {
            t.push_impulse(&deferred);
        }
        self.chain.deferred = deferred;
        self.chain.deferred.clear();
    }
}

#[cfg(test)]
mod tests;
