//! A tree's response to impulses: the change in every link's velocity when spatial impulses act on links and
//! generalized impulses act on joints. It is the articulated-body algorithm run with the impulses as the only
//! forces and no velocity terms (Mirtich 1996, chapter 4; Featherstone 2008, section 7.3), reusing the substep's
//! articulated inertias, so it is exact and costs one pass over the tree.

use kn_math::DVec3;

use super::dynamics::ut;
use super::{Parent, Tree};
use kn_body::Sv;

/// An impulse acting on a tree.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Source {
    /// A spatial impulse (about the link's reference point) on a link.
    Link(usize, Sv),
    /// A generalized impulse on a link's joint coordinates.
    Joint(usize, DVec3),
}

impl Tree {
    /// Computes the velocity change from `sources` into each link's `dv` and `dqd` (and returns the free root's).
    pub fn propagate(&mut self, sources: &[Source]) -> Sv {
        if self.is_lone() {
            return self.propagate_lone(sources);
        }
        for l in &mut self.links {
            l.dyn_.sp = Sv::ZERO;
            l.dyn_.su = DVec3::ZERO;
            l.dyn_.dirty = false;
        }
        for s in sources {
            match *s {
                Source::Link(i, imp) => {
                    if let Some(l) = self.links.get_mut(i) {
                        l.dyn_.sp -= imp;
                        l.dyn_.dirty = true;
                    }
                }
                Source::Joint(i, imp) => {
                    if let Some(l) = self.links.get_mut(i) {
                        l.dyn_.su += imp;
                        l.dyn_.dirty = true;
                    }
                }
            }
        }
        for i in (0..self.links.len()).rev() {
            let Some(link) = self.links.get_mut(i) else { continue };
            if !link.dyn_.dirty {
                continue;
            }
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
                pl.dyn_.dirty = true;
            }
        }
        let mut d_root = Sv::ZERO;
        if let Some(root) = self.links.first()
            && root.parent == Parent::Free
            && root.dyn_.dirty
        {
            d_root = -self.root_ia_inv.mul_motion(root.dyn_.sp);
        }
        for i in 0..self.links.len() {
            let Some(link) = self.links.get(i) else { continue };
            let dv_parent = match link.parent {
                Parent::Free => d_root,
                Parent::World(_) => Sv::ZERO,
                Parent::Link(p) => {
                    self.links.get(p).map_or(Sv::ZERO, |l| l.dyn_.dv.shift_motion(link.dyn_.at - l.dyn_.at))
                }
            };
            let Some(l) = self.links.get_mut(i) else { continue };
            if l.parent == Parent::Free {
                l.dyn_.dv = d_root;
                l.dyn_.dqd = DVec3::ZERO;
                continue;
            }
            let dirty = l.dyn_.dirty;
            let u = if dirty { l.dyn_.su } else { DVec3::ZERO };
            let u_slide = match (&l.slide, dirty) {
                (Some(s), true) => s.su,
                _ => DVec3::ZERO,
            };
            let (dv, dqd, dq_slide) = l.changed(dv_parent, (u, u_slide));
            (l.dyn_.dv, l.dyn_.dqd) = (dv, dqd);
            if let Some(s) = l.slide.as_deref_mut() {
                s.dqd = dq_slide;
            }
        }
        d_root
    }

    /// Applies the impulses: propagates them and adds the velocity changes.
    pub fn apply(&mut self, sources: &[Source]) {
        let d_root = self.propagate(sources);
        if self.is_free() {
            self.root_sv += d_root;
        }
        for l in &mut self.links {
            l.v += l.dyn_.dv;
            l.qd += l.dyn_.dqd;
            if let Some(s) = l.slide.as_deref_mut() {
                s.rate += s.dqd;
            }
        }
    }
}
