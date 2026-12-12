//! The links' momenta kept through a substep's position update.
//!
//! The constraint rows are solved at the free motion's end, and the positions then move on by `h Δv`. The joint
//! rates mean different link velocities in the new configuration: kept unchanged, the end of a long chain's velocity
//! changed with every lever its rates turned through, a heavy load on a rope's end gained kinetic energy at every
//! step, and a ball's rate (a relative angular velocity in world axes) left a thin spinning link's angular velocity
//! off its axes. So the tree is given the rates that best keep each link's momentum `(I_c ω, m v)` from before the
//! move, in the metric of its mass matrix: `q̇ = M⁻¹ Jᵀ p`, the tree's response to its links' momenta applied as
//! impulses at rest (Featherstone, *Rigid Body Dynamics Algorithms*, 2008, section 7.3). That is the closest
//! motion the new configuration allows, in its own mass matrix's metric: a motion it allows is kept exactly, and
//! each link's angular momentum, not its angular velocity, is carried through its turn. It is not a bound on the
//! kinetic energy: `M` is the new configuration's and `p` is changed by the two terms below, so `½ pᵀ M⁻¹ p` may
//! pass the energy before the move (the energy tests of chains and rolling axles watch it). Nor does it keep a free
//! tree's total angular momentum exactly: each link's is held about its own centre, which moves on by `h Δv`, and
//! the total about a fixed point changes by `h Σ Δvᵢ × mᵢ vᵢ` (issue #91, the round 17 review's finding 2).
//!
//! **Which turn, and in which axes** (issue #86). Held fixed in world axes through a turn `δ`, a link's angular
//! momentum `L` reads in its own axes as `L + L × δ`: Euler's gyroscopic term `L × ω` (Goldstein, *Classical
//! Mechanics*, 3rd ed., section 5.6) for the part of the turn the solve's change of velocity made, `δ = h Δω`, which is
//! right, but only half of it. The step's term is `h (L × ω − L_free × ω_free) = h (L × Δω + ΔL × ω_free)`, and the
//! free motion took neither part; the missing `h ΔL × ω_free` is added here. Without it a round body (`I₁ = I₂`)
//! loaded only through its axis gained spin about it at `h I₁ Δω · (a × ω_free)` a substep, where it must keep its
//! spin exactly (`I₃ ω̇₃ = 0`); a ball-eyed cylinder in a steering loop reached 2.1e-6 rad/s in 10 s, and scene A's
//! slender cylinders 0.08 rad/s. The position projection's turn is no motion at all, only a correction, so the
//! momentum turns with the link through it: its value in the link's own axes is kept, and a correction makes no
//! gyroscopic exchange.

use kn_body::{Pose, Si, Sv};
use kn_math::DVec3;

use super::Tree;
use super::response::Source;
use super::tree::world_inertia;

impl Tree {
    /// Sets the rates and the free root's velocity to keep the links' momenta, read from their velocities as the
    /// constraint solver left them, through the move to the current configuration.
    pub fn keep_momenta(&mut self, statics: &[Pose], g: DVec3, h: f64) {
        if self.is_lone() || self.links.is_empty() {
            return;
        }
        let momenta: Vec<Source> = self
            .links
            .iter()
            .enumerate()
            .map(|(i, l)| {
                let at_free = world_inertia(l.rk.rot_free, l.inertia);
                let p = Si::rigid(l.mass, DVec3::ZERO, at_free).mul_motion(l.v);
                // The half of the step's gyroscopic term that holding `L` through the solve's turn leaves out
                // (module documentation).
                let gyro = (at_free * (l.v.ang - l.rk.w_free)).cross(l.rk.w_free) * h;
                // Through the projection's turn, `L` turns with the link.
                let turn = l.pose.rotation * l.rk.rot_moved.inverse();
                Source::Link(i, Sv::new(turn * (p.ang + gyro), p.lin))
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
