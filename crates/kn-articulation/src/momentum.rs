//! The links' momenta kept through a substep's position update.
//!
//! The constraint rows are solved at the free motion's end, and the positions then move on by `h Δv`. The joint
//! rates mean different link velocities in the new configuration: kept unchanged, the end of a long chain's velocity
//! changed with every lever its rates turned through, a heavy load on a rope's end gained kinetic energy at every
//! step, and a ball's rate (a relative angular velocity in world axes) left a thin spinning link's angular velocity
//! off its axes. So the tree is given the rates that best keep each link's momentum `(I_c ω, m v)` from before the
//! move, in the metric of its mass matrix: `q̇ = M⁻¹ Jᵀ p`, the tree's response to its links' momenta applied as
//! impulses at rest (Featherstone, *Rigid Body Dynamics Algorithms*, 2008, section 7.3). That is the closest
//! motion the new configuration allows, so the kinetic energy never rises (`½ pᵀ M⁻¹ p ≤ ½ vᵀ M v`), a motion the
//! new configuration allows is kept exactly, and each link's angular momentum, not its angular velocity, is carried
//! through its turn.

use kn_body::{Pose, Si};
use kn_math::DVec3;

use super::Tree;
use super::response::Source;
use super::tree::world_inertia;

impl Tree {
    /// Sets the rates and the free root's velocity to keep the links' momenta, read from their velocities as the
    /// constraint solver left them, through the move to the current configuration.
    pub fn keep_momenta(&mut self, statics: &[Pose], g: DVec3) {
        if self.is_lone() || self.links.is_empty() {
            return;
        }
        let momenta: Vec<Source> = self
            .links
            .iter()
            .enumerate()
            .map(|(i, l)| {
                let inertia = Si::rigid(l.mass, DVec3::ZERO, world_inertia(l.rk.rot_free, l.inertia));
                Source::Link(i, inertia.mul_motion(l.v))
            })
            .collect();
        // The articulated inertias of the new configuration, bare: with no step the joints' springs, dampers and
        // drives add no implicit armature (`h c + h² k`), which would take their damping out of the motion again
        // (its bias terms are not used).
        if !self.articulated_body(statics, g, 0.0) {
            return;
        }
        let d_root = self.propagate(&momenta);
        if self.is_free() {
            self.root_sv = d_root;
            self.root_w = d_root.ang;
            self.root_v = d_root.lin;
        }
        for l in &mut self.links {
            l.qd = l.dyn_.dqd;
        }
        self.refresh_velocities();
    }
}
