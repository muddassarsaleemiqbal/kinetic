//! A tree's answers to impulses while springs and dampers on its joints push back at once (decisions §1370).
//!
//! A person's muscles are thirty rows, each a spring and a damper on one joint's coordinates whose impulse is taken at the
//! rate the solve leaves: `λ = −S (b + j · q̇)`, `S` one number. Where nothing bounds it, such a row is no unknown. Put into
//! the tree's own equations of motion it is a term on its joint's diagonal, `D = Sᵀ Iᴬ S + Σ S j jᵀ`, the way a joint's own
//! damper already is (`dynamics.rs`, the armature; Featherstone, *Rigid Body Dynamics Algorithms*, 2008, §9.6; MuJoCo's
//! implicit integrators put a joint's damping there, Todorov, Erez and Tassa, "MuJoCo: a physics engine for model-based
//! control", IROS 2012), and the tree then answers every other impulse, a contact's or a stop's, with those rows' own answers
//! in its velocities: [`Tree::push_impulse`], [`Tree::respond`] and `Ω` as they stand, to the same cost.
//!
//! The articulated inertias are found again from the links' own ([`Tree::own_inertias`]), since a difference of two would
//! lose a light link beside a heavy one to rounding.

use kn_body::{Si, Sv};
use kn_math::{DMat3, DVec3};

use super::dynamics::{invert_spatial, reduce_inertia};
use super::{Parent, Tree};

/// What each link answers impulses with, and the free root ([`Tree::answers_kept`]).
#[derive(Clone, Debug, Default)]
pub struct Kept {
    links: Vec<Answers>,
    root: Si,
}

/// One link's `U`, `D⁻¹` and `Ω`.
#[derive(Clone, Copy, Debug)]
struct Answers {
    u: [Sv; 3],
    dinv: DMat3,
    omega: [Sv; 6],
}

impl Tree {
    /// Whether springs can be put on its joints so ([`Tree::answer_sprung`]): a tree of links none of which is damped on its
    /// own (its share of the inertia goes by the free motion's steps) or slides in a bushing.
    #[must_use]
    pub fn takes_springs(&self) -> bool {
        !self.is_lone() && self.links.iter().all(|l| l.slide.is_none() && l.damping.is_zero() && !l.dyn_.locked)
    }

    /// What it answers impulses with now, to be put back by [`Tree::answer_as`].
    #[must_use]
    pub fn answers_kept(&self) -> Kept {
        let of = |l: &crate::Link| Answers { u: l.dyn_.u, dinv: l.dyn_.dinv, omega: l.dyn_.omega };
        Kept { links: self.links.iter().map(of).collect(), root: self.root_ia_inv }
    }

    /// Puts back what it answered impulses with, its links' `Ω` too if they were found again since. The impulses still pending are
    /// taken with what it answers now first.
    pub fn answer_as(&mut self, kept: &Kept, omega: bool) {
        self.flush();
        for (l, a) in self.links.iter_mut().zip(&kept.links) {
            l.dyn_.u = a.u;
            l.dyn_.dinv = a.dinv;
            if omega {
                l.dyn_.omega = a.omega;
            }
        }
        self.root_ia_inv = kept.root;
        self.flat.left(true);
    }

    /// Has it answer impulses with `springs`, `Σ S j jᵀ` on each link's joint coordinates, where its last free motion left it; its links' `Ω`
    /// are left as they were ([`Tree::compute_omega`]). False if its free root's inertia is singular.
    pub fn answer_sprung(&mut self, springs: &[DMat3]) -> bool {
        self.flush();
        if let Some(found) = self.answer_flat(springs) {
            return found;
        }
        for l in &mut self.links {
            l.dyn_.ia = l.central_inertia(l.rk.rot_free);
        }
        for (i, spring) in springs.iter().enumerate().take(self.links.len()).rev() {
            let Some(link) = self.links.get_mut(i) else { continue };
            let (parent, at) = (link.parent, link.dyn_.at);
            let Parent::Link(p) = parent else {
                if matches!(parent, Parent::World(_)) {
                    reduce_inertia(&mut link.dyn_, *spring);
                }
                continue;
            };
            let up = reduce_inertia(&mut link.dyn_, *spring);
            if let Some(pl) = self.links.get_mut(p) {
                pl.dyn_.ia += up.shift(at - pl.dyn_.at);
            }
        }
        if self.is_free() {
            let Some(inv) = self.links.first().and_then(|root| invert_spatial(&root.dyn_.ia)) else { return false };
            self.root_ia_inv = inv;
        }
        true
    }

    /// Joint `i`'s rate change for each unit impulse on its own coordinates, column by column, the rest of the tree free to
    /// respond: `D⁻¹ + D⁻¹ Uᵀ Ωₚ U D⁻¹`, `Ωₚ` its parent's (from the last [`Tree::compute_omega`]).
    #[must_use]
    pub fn joint_answer(&self, i: usize) -> DMat3 {
        if let Some(found) = self.joint_flat(i) {
            return found;
        }
        let Some(l) = self.links.get(i) else { return DMat3::ZERO };
        let dy = &l.dyn_;
        let column = |e: DVec3| {
            let own = dy.d_solve(e);
            let Parent::Link(p) = l.parent else { return own };
            let Some(parent) = self.links.get(p) else { return own };
            let d = dy.at - parent.dyn_.at;
            let dv = self.omega_mul(p, -dy.u_mul(own).shift_force(d)).shift_motion(d);
            own - dy.d_solve(dy.u_onto(dv))
        };
        if dy.n == 1 {
            return DMat3::from_cols(column(DVec3::X), DVec3::ZERO, DVec3::ZERO);
        }
        DMat3::from_cols(column(DVec3::X), column(DVec3::Y), column(DVec3::Z))
    }
}

#[cfg(test)]
mod tests;
