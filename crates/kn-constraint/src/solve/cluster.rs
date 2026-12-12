//! Rows batched by subtree cluster (spike `train`, decisions §34; `docs/research/one-huge-island.md`, rank 1): a run of consecutive rows each
//! on one link, the links a handle `h` and children of it (a wagon's chassis and its wheels), is solved against the
//! cluster's exact local response (`kn-articulation`, `cluster.rs`): one read at `h` when it starts, every row's
//! velocity and impulse local, and one push of the members' summed impulses when it ends. The rows' order is
//! unchanged, so it is the same Gauss-Seidel, to rounding.

use kn_articulation::Source;
use kn_body::Sv;

use crate::part::Part;

/// The most links a cluster holds (its handle and children).
const MAX: usize = 8;

/// A cluster: its tree and handle, the handle's pending change when it began, the cluster's own change at the handle
/// since, and its members (link, velocity when it joined, the impulse on it since).
#[derive(Clone, Copy)]
pub(super) struct Cluster {
    pub(super) tree: usize,
    handle: usize,
    dv_h: Sv,
    delta_h: Sv,
    at_h: Sv,
    members: [(usize, Sv, Sv); MAX],
    n: usize,
}

impl Part<'_> {
    /// The handle of link `link`'s cluster: its parent, or itself at a root.
    fn handle_of(&self, tree: usize, link: usize) -> usize {
        self.trees.get(tree).and_then(|t| t.parent_link(link)).unwrap_or(link)
    }

    /// Starts a cluster for a row on `link`: one read at its handle.
    pub(super) fn begin_cluster(&mut self, tree: usize, link: usize) -> Cluster {
        let handle = self.handle_of(tree, link);
        let dv_h = self.chain_read(tree, handle);
        Cluster {
            tree,
            handle,
            dv_h,
            delta_h: Sv::ZERO,
            at_h: Sv::ZERO,
            members: [(usize::MAX, Sv::ZERO, Sv::ZERO); MAX],
            n: 0,
        }
    }

    /// Whether a row on `link` of `tree` belongs in cluster `c`. A child of the handle with impulses deferred below
    /// it (the cursor an up move left) does not: [`Part::member`] would read it through the pending sums, which lack
    /// its own joint's share of them; its row ends the cluster, and its own cluster commits the chain.
    pub(super) fn fits(&self, c: &Cluster, tree: usize, link: usize) -> bool {
        if tree != c.tree {
            return false;
        }
        let near = link == c.handle
            || (self.trees.get(tree).and_then(|t| t.parent_link(link)) == Some(c.handle)
                && !self.holds_deferred(tree, link));
        near && (c.members.iter().take(c.n).any(|m| m.0 == link) || c.n < MAX)
    }

    /// `link`'s slot in cluster `c`, added if new (its velocity read from the handle's, one step out).
    pub(super) fn member(&self, c: &mut Cluster, link: usize) -> Option<usize> {
        if let Some(i) = c.members.iter().take(c.n).position(|m| m.0 == link) {
            return Some(i);
        }
        let t = self.trees.get(c.tree)?;
        let v = t.link_velocity(link)
            + if link == c.handle { c.dv_h } else { t.child_change(link, c.dv_h, t.pending_u_of(link)) };
        let slot = c.members.get_mut(c.n)?;
        *slot = (link, v, Sv::ZERO);
        c.n += 1;
        Some(c.n - 1)
    }

    /// Member `i`'s velocity now, the cluster's impulses included.
    pub(super) fn cluster_velocity(&self, c: &Cluster, i: usize) -> Sv {
        let (Some(&(link, v, own)), Some(t)) = (c.members.get(i), self.trees.get(c.tree)) else { return Sv::ZERO };
        v + if link == c.handle { c.delta_h } else { t.child_change(link, c.delta_h, t.joint_share(link, own)) }
    }

    /// Adds an impulse `f` on member `i`.
    pub(super) fn cluster_apply(&self, c: &mut Cluster, i: usize, f: Sv) {
        let Some(t) = self.trees.get(c.tree) else { return };
        let Some(m) = c.members.get_mut(i) else { return };
        m.2 += f;
        let at_h = if m.0 == c.handle { f } else { t.transmit(m.0, f) };
        c.at_h += at_h;
        c.delta_h += t.omega_mul(c.handle, at_h);
    }

    /// Puts a row on one link (`single`: its tree, link and direction) in the cluster `cl`, ending the cluster it does
    /// not fit and starting one, and returns its member's slot; a row on several links ends the cluster, and, read and
    /// pushed the general way (`general`), first commits the chain, whose deferred impulses its read must see.
    pub(super) fn join_cluster(
        &mut self,
        cl: &mut Option<Cluster>,
        single: Option<(usize, usize, Sv)>,
        general: bool,
    ) -> Option<usize> {
        if cl.as_ref().is_some_and(|c| single.is_none_or(|(t, l, _)| !self.fits(c, t, l))) {
            self.end_cluster(cl);
        }
        match single {
            Some((tree, link, _)) => {
                if cl.is_none() {
                    *cl = Some(self.begin_cluster(tree, link));
                    // The new cluster's read can be the chain's up move past `link` itself (a full cluster at `link`
                    // ended by `link`'s own row), leaving `link` holding the impulses deferred below it, which a member
                    // read through the pending sums lacks (`Part::fits`); the chain is committed and the cluster
                    // begun again from a fresh read (the round 19 review, finding 7).
                    if cl.as_ref().is_some_and(|c| c.handle != link && self.holds_deferred(tree, link)) {
                        *cl = None;
                        self.chain_commit();
                        *cl = Some(self.begin_cluster(tree, link));
                    }
                }
                let c = cl.as_mut()?;
                self.member(c, link)
            }
            None => {
                if general {
                    self.chain_commit();
                }
                None
            }
        }
    }

    /// Ends the cluster: its members' impulses pushed up the tree once.
    pub(super) fn end_cluster(&mut self, cluster: &mut Option<Cluster>) {
        let Some(c) = cluster.take() else { return };
        let mut sources = [Source::Link(0, Sv::ZERO); MAX];
        let mut n = 0;
        for &(link, _, f) in c.members.iter().take(c.n) {
            if f != Sv::ZERO
                && let Some(s) = sources.get_mut(n)
            {
                *s = Source::Link(link, f);
                n += 1;
            }
        }
        if n == 0 {
            return;
        }
        self.chain_push(c.tree, c.handle, c.delta_h, c.at_h, sources.get(..n).unwrap_or(&[]));
    }
}
