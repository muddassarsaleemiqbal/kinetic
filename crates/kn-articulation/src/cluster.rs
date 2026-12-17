//! A subtree cluster's local response: a handle link `h` and some of its children, solved together against their
//! exact coupled block, with one read at `h` and one push from it (spike `train`, decisions §34; `docs/research/one-huge-island.md`, rank 1).
//!
//! From the impulse response of `sparse.rs` (Mirtich 1996, chapter 4; Featherstone 2008, sections 7.3 and 10.2):
//!
//! - an impulse `f` at a child `c` of `h` reaches `h` as `X P_c f`, `P_c = 1 − U_c D_c⁻¹ S_cᵀ`, `X` the shift of a
//!   force from `c`'s reference point to `h`'s ([`Tree::transmit`]);
//! - `h`'s velocity changes by `Ω_h` times what reaches it, `Ω_h` the whole tree's operational-space inverse inertia
//!   at `h` (`omega.rs`);
//! - a child `c` of `h` then changes by `h`'s change brought out to it less its joint's share, plus its own joint's
//!   answer to the impulse on it, `Q_c Xᵀ Δv_h + S_c D_c⁻¹ S_cᵀ F_c` with `Q_c = P_cᵀ` ([`Tree::child_change`]).
//!
//! So the cluster's velocities are exact (to rounding) at every row while its impulses stay local, and the sum of
//! its impulses is pushed up the tree once, which by linearity leaves the same pending sums as a push a row.

use kn_body::Sv;
use kn_math::DVec3;

use super::dynamics::{u_mul, ut};
use super::{Parent, Tree};

impl Tree {
    /// Link `k`'s parent link, if it hangs from one.
    #[must_use]
    pub fn parent_link(&self, k: usize) -> Option<usize> {
        match self.links.get(k)?.parent {
            Parent::Link(p) => Some(p),
            Parent::Free | Parent::World(_) => None,
        }
    }

    /// Child `k`'s velocity change for its parent's change `dv_parent` and joint-space impulses `su` on its own joint
    /// and a bushing's slide ([`Tree::joint_share`]): the outward pass's step, `X dv_p + S D⁻¹ (su − Uᵀ X dv_p)`.
    #[must_use]
    pub fn child_change(&self, k: usize, dv_parent: Sv, su: (DVec3, DVec3)) -> Sv {
        let Some(l) = self.links.get(k) else { return Sv::ZERO };
        let at_parent = self.parent_link(k).and_then(|p| self.links.get(p)).map_or(l.dyn_.at, |p| p.dyn_.at);
        let dy = &l.dyn_;
        let back = dv_parent.shift_motion(dy.at - at_parent);
        if l.slide.is_some() {
            return l.changed(back, su).0;
        }
        back + u_mul(&dy.s, dy.dinv * (su.0 - ut(&dy.u, back)))
    }

    /// The joint-space impulse `Sᵀ f` a spatial impulse `f` on link `k` puts on its own joint, and on a bushing's slide
    /// (zero for any other joint).
    #[must_use]
    pub fn joint_share(&self, k: usize, f: Sv) -> (DVec3, DVec3) {
        let Some(l) = self.links.get(k) else { return (DVec3::ZERO, DVec3::ZERO) };
        let su = ut(&l.dyn_.s, f);
        // A bushing's slide's: `−S_tᵀ` of what its ball passes on for the impulse `f` (`slide.rs`).
        let slide = if l.slide.is_some() { l.passed_on(-f, su).1 } else { DVec3::ZERO };
        (su, slide)
    }

    /// The spatial impulse `X P_k f` that an impulse `f` on child `k` passes to its parent.
    #[must_use]
    pub fn transmit(&self, k: usize, f: Sv) -> Sv {
        let Some(l) = self.links.get(k) else { return Sv::ZERO };
        let at_parent = self.parent_link(k).and_then(|p| self.links.get(p)).map_or(l.dyn_.at, |p| p.dyn_.at);
        let dy = &l.dyn_;
        let up = f - u_mul(&dy.u, dy.dinv * ut(&dy.s, f));
        let up = l.slide.as_ref().map_or(up, |s| s.pass_in(up, DVec3::ZERO).0);
        up.shift_force(dy.at - at_parent)
    }

    /// Link `k`'s pending joint-space impulses, its joint's and a bushing's slide's (`sparse.rs`).
    #[must_use]
    pub fn pending_u_of(&self, k: usize) -> (DVec3, DVec3) {
        self.links.get(k).map_or((DVec3::ZERO, DVec3::ZERO), |l| {
            (l.dyn_.pending_u, l.slide.as_ref().map_or(DVec3::ZERO, |s| s.pending_u))
        })
    }

    /// Link `k`'s velocity before the pending impulses.
    #[must_use]
    pub fn link_velocity(&self, k: usize) -> Sv {
        self.links.get(k).map_or(Sv::ZERO, |l| l.v)
    }

    /// Every link's velocity change from the pending impulses along the path from the root to `k`, root first, into
    /// `out`: the outward pass of [`Tree::pending_at`], each step kept (none pending: all zero).
    pub fn pending_path(&mut self, k: usize, out: &mut Vec<(usize, Sv)>) {
        out.clear();
        let mut i = k;
        while let Some(l) = self.links.get(i) {
            out.push((i, Sv::ZERO));
            match l.parent {
                Parent::Link(p) => i = p,
                Parent::Free | Parent::World(_) => break,
            }
        }
        out.reverse();
        if !self.pending {
            return;
        }
        let root = if self.is_free() { -self.root_ia_inv.mul_motion(self.pending_root) } else { Sv::ZERO };
        let (mut dv, mut at) = (Sv::ZERO, DVec3::ZERO);
        for entry in out.iter_mut() {
            let Some(l) = self.links.get(entry.0) else { continue };
            let dy = &l.dyn_;
            let dv_parent = match l.parent {
                Parent::Free => {
                    dv = root;
                    at = dy.at;
                    entry.1 = dv;
                    continue;
                }
                Parent::World(_) => Sv::ZERO,
                Parent::Link(_) => dv.shift_motion(dy.at - at),
            };
            let u_slide = l.slide.as_ref().map_or(DVec3::ZERO, |s| s.pending_u);
            dv = l.changed(dv_parent, (dy.pending_u, u_slide)).0;
            at = dy.at;
            entry.1 = dv;
        }
    }
}

#[cfg(test)]
mod tests;
