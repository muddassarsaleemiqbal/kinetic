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

use super::dynamics::ut;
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
            let u_slide = l.slide.as_ref().map_or(DVec3::ZERO, |s| s.su);
            let (dv, dqd, dq_slide) = l.changed(dv_parent, (l.dyn_.su, u_slide));
            (l.dyn_.dv, l.dyn_.dqd) = (dv, dqd);
            if let Some(s) = l.slide.as_deref_mut() {
                s.dqd = dq_slide;
            }
        }
        d_root
    }

    /// Whether a joint on `span` has a spring on its own coordinates, whose armature [`Tree::spring_energy`] reads.
    #[must_use]
    pub fn springs_on(&self, span: &[usize]) -> bool {
        span.iter().any(|&i| {
            self.links
                .get(i)
                .and_then(|l| l.joint)
                .is_some_and(|(_, desc)| crate::dynamics::spring_armature(&desc, 1.0) > 0.0)
        })
    }

    /// Twice the kinetic energy the joint springs' armature holds of the response [`Tree::respond`] last found along
    /// `span`: `Σ Aᵢ |Δq̇ᵢ|²`, with `Aᵢ = ¼ h² kᵢ` each spring's armature for the substep `h` the tree's articulated
    /// inertias were last found at (`dynamics.rs`, `compliance`). With the whole response's `Δq̇ᵀ M Δq̇`, which is
    /// `J M⁻¹ Jᵀ` for a unit impulse, it splits a row's inertia into the bodies' and the springs' (`kn-constraint`,
    /// `solve.rs`, `row_mass`). The joints off `span` are not read: their responses are not found.
    #[must_use]
    pub fn spring_energy(&self, span: &[usize], h: f64) -> f64 {
        span.iter()
            .filter_map(|&i| self.links.get(i))
            .filter_map(|l| {
                l.joint.map(|(_, desc)| crate::dynamics::spring_armature(&desc, h) * l.dyn_.dqd.length_squared())
            })
            .sum()
    }

    /// Adds `sources`' impulses to the tree's pending ones, along their paths to the root alone. A lone body takes
    /// them at once (its response is one product).
    pub fn push_impulse(&mut self, sources: &[Source]) {
        if self.is_lone() {
            self.apply(sources);
            return;
        }
        if let [first] | [first, _] = sources
            && sources.iter().all(|s| source_link(s) < self.links.len())
        {
            self.push_pair(first, sources.get(1));
            return;
        }
        let mut path = core::mem::take(&mut self.path);
        self.span(sources.iter().map(source_link), &mut path);
        self.inward(&path, sources);
        for &i in &path {
            if let Some(l) = self.links.get_mut(i) {
                l.dyn_.pending_u += l.dyn_.su;
                if let Some(s) = l.slide.as_deref_mut() {
                    s.pending_u += s.su;
                }
                if l.parent == Parent::Free {
                    self.pending_root += l.dyn_.sp;
                }
            }
        }
        self.path = path;
        self.pending = true;
    }

    /// Merge two descending paths without sorting their union. Parents precede
    /// children in storage. Seed both ends before visiting either, so an ancestor's
    /// own source precedes both child contributions, as in inward (Featherstone
    /// 2008, §7.3). Each link receives one pending addition per row as before.
    fn push_pair(&mut self, first: &Source, second: Option<&Source>) {
        // The state writer also sees scratch. Keep the ascending path and
        // the final inward fields, even though pending reads only need the sums.
        self.path.clear();
        let mut a = source_link(first);
        let mut b = second.map(source_link);
        let mut sp = Sv::ZERO;
        let mut su = DVec3::ZERO;
        let mut other_sp = Sv::ZERO;
        let mut other_su = DVec3::ZERO;
        let seed = |s: &Source, p: &mut Sv, u: &mut DVec3| match *s {
            Source::Link(_, imp) => *p -= imp,
            Source::Joint(_, imp) => *u += imp,
        };
        seed(first, &mut sp, &mut su);
        if let Some(s) = second {
            if b == Some(a) {
                seed(s, &mut sp, &mut su);
                b = None;
            } else {
                seed(s, &mut other_sp, &mut other_su);
            }
        }
        loop {
            if let Some(k) = b.as_mut()
                && *k > a
            {
                core::mem::swap(&mut a, k);
                core::mem::swap(&mut sp, &mut other_sp);
                core::mem::swap(&mut su, &mut other_su);
            }
            let Some(link) = self.links.get_mut(a) else { break };
            let dy = &mut link.dyn_;
            su -= ut(&dy.s, sp);
            self.path.push(a);
            dy.sp = sp;
            dy.su = su;
            dy.pending_u += su;
            // A bushing's slide keeps its own term, whatever it hangs from (`slide.rs`).
            let passed = link.slide.is_some().then(|| link.passed_on(sp, su));
            if let (Some(s), Some((_, u))) = (link.slide.as_deref_mut(), passed) {
                s.su = u;
                s.pending_u += u;
            }
            match link.parent {
                Parent::Link(p) => {
                    let up = match passed {
                        Some((up, _)) => up,
                        None => link.passed_on(sp, su).0,
                    };
                    let at = link.dyn_.at;
                    let Some(parent) = self.links.get(p) else { break };
                    let impulse = up.shift_force(at - parent.dyn_.at);
                    a = p;
                    if b == Some(p) {
                        sp = other_sp + impulse;
                        su = other_su;
                        b = None;
                    } else {
                        sp = Sv::ZERO + impulse;
                        su = DVec3::ZERO;
                    }
                }
                end => {
                    if end == Parent::Free {
                        self.pending_root += sp;
                    }
                    let Some(k) = b.take() else { break };
                    a = k;
                    sp = other_sp;
                    su = other_su;
                }
            }
        }
        self.path.reverse();
        self.pending = true;
    }

    /// Link `k`'s velocity and joint-rate change from the pending impulses, along its path from the root, or `None`
    /// if none are pending.
    pub fn pending_at(&mut self, k: usize) -> Option<(Sv, DVec3)> {
        if !self.pending {
            return None;
        }
        let mut path = core::mem::take(&mut self.path);
        let changes = self.pending_along(k, &mut path);
        self.path = path;
        Some(changes)
    }

    /// Link `k`'s velocity and joint-rate change from the pending impulses, its path gathered in `path`.
    fn pending_along(&self, k: usize, path: &mut Vec<usize>) -> (Sv, DVec3) {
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
            let u_slide = l.slide.as_ref().map_or(DVec3::ZERO, |s| s.pending_u);
            (dv, dqd, _) = l.changed(dv_parent, (dy.pending_u, u_slide));
            at = dy.at;
        }
        (dv, dqd)
    }

    /// [`Self::velocity_at`], of a tree that is shared: with impulses pending, in a path of its own.
    #[must_use]
    pub fn velocity_of(&self, k: usize) -> (Sv, DVec3) {
        let Some(l) = self.links.get(k) else { return (Sv::ZERO, DVec3::ZERO) };
        if !self.pending {
            return (l.v, l.qd);
        }
        let (dv, dqd) = self.pending_along(k, &mut Vec::new());
        (l.v + dv, l.qd + dqd)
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

    /// Whether it has impulses pending ([`Tree::flush`]).
    #[must_use]
    pub const fn is_pushed(&self) -> bool {
        self.pending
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
            let u_slide = l.slide.as_ref().map_or(DVec3::ZERO, |s| s.pending_u);
            let (dv, dqd, dq_slide) = l.changed(dv_parent, (l.dyn_.pending_u, u_slide));
            let dy = &mut l.dyn_;
            (dy.dv, dy.dqd) = (dv, dqd);
            dy.pending_u = DVec3::ZERO;
            l.v += dy.dv;
            l.qd += dy.dqd;
            if let Some(s) = l.slide.as_deref_mut() {
                s.dqd = dq_slide;
                s.rate += dq_slide;
                s.pending_u = DVec3::ZERO;
            }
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
            let (up, su_slide) = link.passed_on(link.dyn_.sp, link.dyn_.su);
            if let Some(s) = link.slide.as_deref_mut() {
                s.su = su_slide;
            }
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
