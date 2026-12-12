//! A tree's response to impulses along the paths they travel, not over the whole tree.
//!
//! The articulated-body algorithm's impulse response (Mirtich 1996, chapter 4; Featherstone 2008, section 7.3) has two
//! passes. The inward one carries an impulse from the link it acts on to the root, and changes the articulated
//! impulses only of that link's ancestors: every other link's is zero. The outward one gives each link's velocity
//! change from its parent's and from its own joint's articulated impulse, so a link's velocity change depends only on
//! the articulated impulses along its own path to the root. Both passes are linear in the impulses.
//!
//! So a constraint row's impulse costs `O(depth)` of its links, not `O(links)` of the tree (Featherstone, *Rigid Body
//! Dynamics Algorithms*, 2008, section 10.2, on the operational-space inverse inertia along a link's support set):
//!
//! - [`Tree::push_impulse`] runs the inward pass along the sources' paths and adds the articulated impulses it leaves
//!   on each link to the tree's pending sums (each link's joint-space term `u`, and the free root's spatial one);
//! - [`Tree::pending_at`] gives one link's velocity change from those sums, by the outward pass along its path alone;
//! - [`Tree::flush`] runs the outward pass once over the whole tree, adds every link's change to its velocity and
//!   clears the sums, when the solver is done with the tree's impulses for a while.
//!
//! The answer is the response to the sum of the impulses, which is the sum of their responses: the same velocities as
//! applying each impulse through the whole tree, to rounding. [`Tree::span`] and [`Tree::respond`] restrict a
//! response to the links a few rows read (a block's matrix, a row's effective mass), for the same reason.

use kn_body::Sv;
use kn_math::DVec3;

use super::dynamics::{u_mul, ut};
use super::response::Source;
use super::{Parent, Tree};

impl Tree {
    /// The links on the paths from `links` to the root, ascending (every parent before its children), each once, into
    /// `out`. Uses the links' scratch marks, which it leaves clear.
    pub fn span(&mut self, links: impl IntoIterator<Item = usize>, out: &mut Vec<usize>) {
        out.clear();
        for start in links {
            let mut i = start;
            while let Some(l) = self.links.get_mut(i) {
                if l.dyn_.mark {
                    break;
                }
                l.dyn_.mark = true;
                out.push(i);
                match l.parent {
                    Parent::Link(p) => i = p,
                    Parent::Free | Parent::World(_) => break,
                }
            }
        }
        for &i in out.iter() {
            if let Some(l) = self.links.get_mut(i) {
                l.dyn_.mark = false;
            }
        }
        out.sort_unstable();
    }

    /// The velocity change at every link of `span` (from [`Tree::span`], holding every source's link) from
    /// `sources` alone, into the links' `dv` and `dqd`; returns the free root's. Pending impulses are not counted.
    pub fn respond(&mut self, span: &[usize], sources: &[Source]) -> Sv {
        if self.is_lone() {
            return self.propagate_lone(sources);
        }
        self.inward(span, sources);
        let d_root = self.root_change(self.links.first().map_or(Sv::ZERO, |r| r.dyn_.sp));
        for &i in span {
            let Some(link) = self.links.get(i) else { continue };
            let dv_parent = match link.parent {
                Parent::Free => {
                    if let Some(l) = self.links.get_mut(i) {
                        l.dyn_.dv = d_root;
                        l.dyn_.dqd = DVec3::ZERO;
                    }
                    continue;
                }
                Parent::World(_) => Sv::ZERO,
                Parent::Link(p) => {
                    self.links.get(p).map_or(Sv::ZERO, |l| l.dyn_.dv.shift_motion(link.dyn_.at - l.dyn_.at))
                }
            };
            let Some(l) = self.links.get_mut(i) else { continue };
            let dy = &mut l.dyn_;
            dy.dqd = dy.dinv * (dy.su - ut(&dy.u, dv_parent));
            dy.dv = dv_parent + u_mul(&dy.s, dy.dqd);
        }
        d_root
    }

    /// Adds `sources`' impulses to the tree's pending ones, along their paths to the root alone. A lone body takes
    /// them at once (its response is one product).
    pub fn push_impulse(&mut self, sources: &[Source]) {
        if self.is_lone() {
            self.apply(sources);
            return;
        }
        let mut path = core::mem::take(&mut self.path);
        self.span(sources.iter().map(source_link), &mut path);
        self.inward(&path, sources);
        for &i in &path {
            if let Some(l) = self.links.get_mut(i) {
                l.dyn_.pending_u += l.dyn_.su;
                if l.parent == Parent::Free {
                    self.pending_root += l.dyn_.sp;
                }
            }
        }
        self.path = path;
        self.pending = true;
    }

    /// Link `k`'s velocity and joint-rate change from the pending impulses, along its path from the root, or `None`
    /// if none are pending.
    pub fn pending_at(&mut self, k: usize) -> Option<(Sv, DVec3)> {
        if !self.pending {
            return None;
        }
        let mut path = core::mem::take(&mut self.path);
        path.clear();
        let mut i = k;
        while let Some(l) = self.links.get(i) {
            path.push(i);
            match l.parent {
                Parent::Link(p) => i = p,
                Parent::Free | Parent::World(_) => break,
            }
        }
        let (mut dv, mut dqd, mut at) = (Sv::ZERO, DVec3::ZERO, DVec3::ZERO);
        for &i in path.iter().rev() {
            let Some(l) = self.links.get(i) else { continue };
            let dy = &l.dyn_;
            let dv_parent = match l.parent {
                Parent::Free => {
                    dv = self.root_change(self.pending_root);
                    dqd = DVec3::ZERO;
                    at = dy.at;
                    continue;
                }
                Parent::World(_) => Sv::ZERO,
                Parent::Link(_) => dv.shift_motion(dy.at - at),
            };
            dqd = dy.dinv * (dy.pending_u - ut(&dy.u, dv_parent));
            dv = dv_parent + u_mul(&dy.s, dqd);
            at = dy.at;
        }
        self.path = path;
        Some((dv, dqd))
    }

    /// Link `k`'s spatial velocity and joint rate, the pending impulses included.
    pub fn velocity_at(&mut self, k: usize) -> (Sv, DVec3) {
        let pending = self.pending_at(k);
        let Some(l) = self.links.get(k) else { return (Sv::ZERO, DVec3::ZERO) };
        match pending {
            Some((dv, dqd)) => (l.v + dv, l.qd + dqd),
            None => (l.v, l.qd),
        }
    }

    /// Adds the pending impulses' velocity changes to every link and the free root, and clears them.
    pub fn flush(&mut self) {
        if !self.pending {
            return;
        }
        let d_root = self.root_change(self.pending_root);
        if self.is_free() {
            self.root_sv += d_root;
        }
        for i in 0..self.links.len() {
            let Some(link) = self.links.get(i) else { continue };
            let dv_parent = match link.parent {
                Parent::Free => {
                    if let Some(l) = self.links.get_mut(i) {
                        l.dyn_.dv = d_root;
                        l.dyn_.dqd = DVec3::ZERO;
                        l.dyn_.pending_u = DVec3::ZERO;
                        l.v += d_root;
                    }
                    continue;
                }
                Parent::World(_) => Sv::ZERO,
                Parent::Link(p) => {
                    self.links.get(p).map_or(Sv::ZERO, |l| l.dyn_.dv.shift_motion(link.dyn_.at - l.dyn_.at))
                }
            };
            let Some(l) = self.links.get_mut(i) else { continue };
            let dy = &mut l.dyn_;
            dy.dqd = dy.dinv * (dy.pending_u - ut(&dy.u, dv_parent));
            dy.dv = dv_parent + u_mul(&dy.s, dy.dqd);
            dy.pending_u = DVec3::ZERO;
            l.v += dy.dv;
            l.qd += dy.dqd;
        }
        self.pending_root = Sv::ZERO;
        self.pending = false;
    }

    /// Whether impulses are pending (pushed and not yet flushed).
    pub fn is_pending(&self) -> bool {
        self.pending
    }

    /// The inward pass over `span` (descending) for `sources`, leaving each link's articulated impulse in `sp` and
    /// its joint-space term in `su`.
    fn inward(&mut self, span: &[usize], sources: &[Source]) {
        for &i in span {
            if let Some(l) = self.links.get_mut(i) {
                l.dyn_.sp = Sv::ZERO;
                l.dyn_.su = DVec3::ZERO;
            }
        }
        for s in sources {
            match *s {
                Source::Link(i, imp) => {
                    if let Some(l) = self.links.get_mut(i) {
                        l.dyn_.sp -= imp;
                    }
                }
                Source::Joint(i, imp) => {
                    if let Some(l) = self.links.get_mut(i) {
                        l.dyn_.su += imp;
                    }
                }
            }
        }
        for &i in span.iter().rev() {
            let Some(link) = self.links.get_mut(i) else { continue };
            let (parent, at) = (link.parent, link.dyn_.at);
            let dy = &mut link.dyn_;
            dy.su -= ut(&dy.s, dy.sp);
            let up = dy.sp + u_mul(&dy.u, dy.dinv * dy.su);
            if let Parent::Link(p) = parent
                && let Some(pl) = self.links.get_mut(p)
            {
                pl.dyn_.sp += up.shift_force(at - pl.dyn_.at);
            }
        }
    }

    /// The free root's velocity change for its articulated impulse `sp` (none if the root is fixed).
    fn root_change(&self, sp: Sv) -> Sv {
        if self.is_free() { -self.root_ia_inv.mul_motion(sp) } else { Sv::ZERO }
    }
}

/// The link an impulse acts on.
fn source_link(s: &Source) -> usize {
    match *s {
        Source::Link(i, _) | Source::Joint(i, _) => i,
    }
}

#[cfg(test)]
pub(crate) mod tests;
