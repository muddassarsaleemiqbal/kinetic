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
//! pass the energy before the move (the energy tests of chains and rolling axles watch it). It is solved by iterative
//! refinement from the rates as they stand (`Tree::move_to`), so a ball's conditioning armature drags no joint the
//! momenta do not move.
//!
//! **A free tree's momentum about its centre of mass is not kept exactly** (issue #91, open). Each link's momentum is
//! held about its own centre, which moves on by `h Δv`, so the total about the tree's centre changes by
//! `h Σ (Δvᵢ − ΔV) × mᵢ vᵢ`, and the projection's moves and the gyroscopic term below change it again: a hinge striking
//! its stop loses 1.5e-4 of it at the impact, a ball-jointed triangle whose loop works 3.3e-5 a step, a pair spinning on
//! a slider's stop 8.6e-4 on its first substep there (at one substep a step; as `h²`). The rows are solved at the free
//! motion's end, where their impulses are moment-free, while the positions move on as from the substep's start;
//! symplectic Euler and SHAKE keep the momentum map exactly only when the constraint forces act along the Jacobian at
//! the configuration the step starts from (Leimkuhler & Reich, *Simulating Hamiltonian Dynamics*, 2004, sections 4.3
//! and 7.2; Marsden & West, *Acta Numerica* 10, 2001, section 1.3). Round 19 gave the difference back as a rigid turn
//! of the whole tree; it spun a rotor on a ball at its own centre, whose spin nothing can change, read its target from
//! velocities a join had discarded, and with a stop's end rate made energy (the round 19 review, findings 1–4 and 12).
//! Carrying the tree's generalized momenta through the move instead (`J` at the free motion's end) kept the momentum to
//! 6e-6 at the stop, but the chains then gained energy (a fifty-link chain 304 J in 410 steps): `½ pᵀ M⁻¹ p` is not
//! bounded once `p` is held while `M` changes (branch `exp/canonical-remap`, decisions §36). Both together need the
//! substep's integrator made variational, the rows and the move at one configuration.
//!
//! Holding each link's momentum about a fixed point instead (`L + (c_free − c_moved) × p`) keeps the total too, but
//! puts `h Δvᵢ × mᵢ vᵢ` into each link's spin: a wheel rolling at `u` on a contact that holds its weight (`Δv = g h`)
//! spins up by `h² g u / k²` a substep (its radius of gyration `k`), about 5 rad/s² at 10 m/s, and ten tests broke.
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

use super::response::Source;
use super::tree::world_inertia;
use super::{Link, Tree};

impl Tree {
    /// Sets the rates and the free root's velocity to keep the links' momenta, read from their velocities as the
    /// constraint solver left them, through the move to the current configuration.
    pub fn keep_momenta(&mut self, statics: &[Pose], g: DVec3, h: f64) {
        if self.is_lone() || self.links.is_empty() {
            return;
        }
        let momenta: Vec<Sv> = self
            .links
            .iter()
            .map(|l| {
                let at_free = world_inertia(l.rk.rot_free, l.inertia);
                let p = Si::rigid(l.mass, DVec3::ZERO, at_free).mul_motion(l.v);
                // The half of the step's gyroscopic term that holding `L` through the solve's turn leaves out
                // (module documentation).
                let gyro = (at_free * (l.v.ang - l.rk.w_free)).cross(l.rk.w_free) * h;
                // Through the projection's turn, `L` turns with the link.
                let turn = l.pose.rotation * l.rk.rot_moved.inverse();
                Sv::new(turn * (p.ang + gyro), p.lin)
            })
            .collect();
        // The articulated inertias of the new configuration, bare: with no step the joints' springs, dampers and
        // drives add no implicit armature (`h c + h² k`), which would take their damping out of the motion again
        // (its bias terms are not used). Its pass also reads the links' velocities there at the rates as they stand.
        if !self.articulated_body(statics, g, 0.0) {
            return;
        }
        self.move_to(&momenta);
    }

    /// Moves its rates and free root's velocity, from where they stand, to the motion its joints allow closest, in its
    /// mass matrix's metric, to the links' momenta `p`, each about its link's centre of mass at the present pose:
    /// `q̇ = M⁻¹ Jᵀ p`, the tree's response to the momenta applied as impulses at rest (Featherstone, *Rigid Body
    /// Dynamics Algorithms*, 2008, section 7.3). It is a perfectly inelastic impact through its joints: their impulses
    /// are internal, so a free tree's linear and angular momentum are kept, and its kinetic energy is no more than the
    /// links' own.
    pub fn take_momenta(&mut self, statics: &[Pose], p: &[Sv]) {
        if self.is_lone() || self.links.is_empty() {
            return;
        }
        if self.articulated_body(statics, DVec3::ZERO, 0.0) {
            self.move_to(p);
        }
    }

    /// Solves `M q̇ = Jᵀ p` in the configuration whose articulated inertias were just found, by iterative refinement
    /// from the rates as they stand: `q̇ += (M + A)⁻¹ Jᵀ (p − I v)`, [`REFINE`] times after the first, each with the
    /// links' velocities `v` at the rates so far (Higham, *Accuracy and Stability of Numerical Algorithms*, 2nd ed.,
    /// 2002, chapter 12). The articulated solve carries a ball's conditioning armature `A` (`dynamics.rs`), which
    /// bounds its rounding; a single solve, `(M + A)⁻¹ Jᵀ p`, was off by `A` against `M`: a rotor on a ball at its own
    /// centre was dragged along by its carrier's whole spin through the armature's 1e-8 of its inertia, 1e-7 rad/s a
    /// substep under a pair turning at 10 rad/s (the round 19 review, finding 2, once the rigid turn had gone), and a
    /// thin rod's armature is 1e-5 of its inertia about its own axis. Each refinement takes what is left by that ratio.
    fn move_to(&mut self, p: &[Sv]) {
        for _ in 0..=REFINE {
            let lack: Vec<Source> =
                self.links.iter().zip(p).enumerate().map(|(i, (l, &m))| Source::Link(i, m - l.momentum())).collect();
            let d_root = self.propagate(&lack);
            if self.is_free() {
                self.root_sv += d_root;
                self.root_w = self.root_sv.ang;
                self.root_v = self.root_sv.lin;
            }
            for l in &mut self.links {
                l.qd += l.dyn_.dqd;
            }
            self.refresh_velocities();
        }
    }
}

/// Refinements of the momenta's solve after its first (`Tree::move_to`): three solves take a thin rod's 1e-5 to 1e-15.
const REFINE: usize = 2;

impl Link {
    /// Its momentum about its centre of mass, as it moves now, in world axes: `(I ω, m v)`.
    #[must_use]
    pub fn momentum(&self) -> Sv {
        let v = self.v.point_velocity(self.pose.position - self.dyn_.at);
        Sv::new(world_inertia(self.pose.rotation, self.inertia) * self.v.ang, v * self.mass)
    }
}
