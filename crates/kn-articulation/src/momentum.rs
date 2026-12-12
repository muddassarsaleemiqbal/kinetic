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
//! pass the energy before the move (the energy tests of chains and rolling axles watch it).
//!
//! **A free tree's momentum about its centre of mass** (issue #91). Each link's momentum is held about its own centre,
//! which moves on by `h Δv`, so the total about the tree's centre changes by `h Σ (Δvᵢ − ΔV) × mᵢ vᵢ`, and the
//! projection's moves and the gyroscopic term below change it again: a free ball-jointed triangle lost 2.5e-8 of its
//! angular momentum a step through its loop's rows, a hinge striking its stop 3.1e-4. The cause is the rows'
//! Jacobian: it is taken at the free motion's end, where the impulses are moment-free, while the positions are
//! integrated as from the substep's start (`q + h v`). Symplectic Euler and SHAKE keep the momentum map exactly only
//! when the constraint forces act along the Jacobian at the configuration the step starts from (Leimkuhler & Reich,
//! *Simulating Hamiltonian Dynamics*, 2004, sections 4.3 and 7.2; the discrete Noether theorem, Marsden & West, *Acta
//! Numerica* 10, 2001, section 1.3). So the position move and the projection are made momentum-neutral instead: the
//! links' momentum about the tree's centre at the free motion's end is the total after the move, and the difference is
//! given back as a rigid turn of the whole tree, `δΩ = I_c⁻¹ (L_free − L_moved)` about the new centre (its locked
//! inertia `I_c`). A rigid turn changes no joint rate and no linear momentum.
//!
//! Which momentum: if every row of the substep was the tree's own (a loop's between its links, a joint's stop), the
//! momentum before the rows, which they add none to; each pushes a loop's two bodies at their own anchors, whose gap
//! `e` gives the pair a moment `e × λ` (pushed at one point instead, a rod's eye was pushed off its axis and spun,
//! `kn-physics` test `a_ball_eyed_cylinder_in_a_closed_loop_keeps_no_spin`). If a row reached it from outside (a
//! contact, a joint to another body), the momentum as the solve left it, what crossed its boundary included, as a lone
//! body (a tree of one, held about its own centre) already kept it. And through the free motion, a free tree that
//! nothing outside acts on but gravity keeps its momentum from the substep's start, which the Runge-Kutta stages
//! (an error near `(ω h)⁵`) and a loop's held forces at its anchors' gap do not keep exactly (`rk4.rs`).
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
use kn_math::{DMat3, DQuat, DVec3};

use super::dynamics::ut;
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
        // Each link's momentum at the free motion's end, where the solve left its velocity (`dyn_.at` is its centre
        // there, `rot_free` its rotation, `dyn_.s` its joint's motion there).
        let mut held: Vec<Sv> = self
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
        // The tree's generalized momenta there, `Jᵀ p`: each joint's the momentum of everything beyond it along its
        // motions, the free root's the whole tree's about the root's reference point (Featherstone, *Rigid Body
        // Dynamics Algorithms*, 2008, section 7.3, the backward pass).
        let mut joint = vec![DVec3::ZERO; self.links.len()];
        for i in (0..self.links.len()).rev() {
            let (Some(l), Some(&hi)) = (self.links.get(i), held.get(i)) else { continue };
            if let Some(p) = joint.get_mut(i) {
                *p = ut(&l.dyn_.s, hi);
            }
            if let super::Parent::Link(pi) = l.parent
                && let Some(pl) = self.links.get(pi)
            {
                let up = hi.shift_force(l.dyn_.at - pl.dyn_.at);
                if let Some(hp) = held.get_mut(pi) {
                    *hp += up;
                }
            }
        }
        let root = self.links.first().map(|l| (l.dyn_.at, held.first().copied().unwrap_or(Sv::ZERO)));
        // The articulated inertias of the new configuration, bare: with no step the joints' springs, dampers and
        // drives add no implicit armature (`h c + h² k`), which would take their damping out of the motion again
        // (its bias terms are not used).
        if !self.articulated_body(statics, g, 0.0) {
            return;
        }
        // The same generalized momenta in the new configuration: `q̇ = M⁻¹ p`. The free root's is held about the same
        // point in the world, so the whole tree's angular momentum about it is kept exactly.
        let free = self.is_free();
        let sources: Vec<Source> = self
            .links
            .iter()
            .enumerate()
            .map(|(i, l)| match (i, root) {
                (0, Some((at_free, p))) if free => Source::Link(0, p.shift_force(at_free - l.dyn_.at)),
                _ => Source::Joint(i, joint.get(i).copied().unwrap_or(DVec3::ZERO)),
            })
            .collect();
        let d_root = self.propagate(&sources);
        if free {
            self.root_sv = d_root;
            self.root_w = d_root.ang;
            self.root_v = d_root.lin;
        }
        for l in &mut self.links {
            l.qd = l.dyn_.dqd;
        }
        self.refresh_velocities();
    }

    /// The links' angular momentum about the tree's centre of mass, each at its reference point `dyn_.at` (where its
    /// velocity `v` is) and turned by `rotation(link)`, and that centre.
    pub(crate) fn central_momentum(&self, rotation: impl Fn(&Link) -> DQuat) -> (DVec3, DVec3) {
        let mass: f64 = self.links.iter().map(|l| l.mass).sum();
        if mass <= 0.0 {
            return (DVec3::ZERO, DVec3::ZERO);
        }
        let centre = self.links.iter().map(|l| l.dyn_.at * l.mass).sum::<DVec3>() / mass;
        let l = self
            .links
            .iter()
            .map(|l| world_inertia(rotation(l), l.inertia) * l.v.ang + (l.dyn_.at - centre).cross(l.v.lin * l.mass))
            .sum();
        (l, centre)
    }

    /// Gives a free tree the angular momentum `want` about its centre of mass by turning it rigidly about that
    /// centre: its root's velocity changed by `(δΩ, δΩ × (a − c))`, its rates kept (module documentation).
    pub(crate) fn turn_rigidly_to(&mut self, want: DVec3) {
        let mass: f64 = self.links.iter().map(|l| l.mass).sum();
        if mass <= 0.0 {
            return;
        }
        let centre = self.links.iter().map(|l| l.dyn_.at * l.mass).sum::<DVec3>() / mass;
        // The momentum about the centre and the locked inertia there, in one pass.
        let (now, locked) = self.links.iter().fold((DVec3::ZERO, DMat3::ZERO), |(h, k), l| {
            let (d, own) = (l.dyn_.at - centre, world_inertia(l.pose.rotation, l.inertia));
            let arm = (DMat3::from_diagonal(DVec3::splat(d.length_squared())) - outer(d, d)) * l.mass;
            (h + own * l.v.ang + d.cross(l.v.lin * l.mass), k + own + arm)
        });
        if locked.determinant() <= 0.0 {
            return;
        }
        let turn = locked.inverse() * (want - now);
        let Some(root_at) = self.links.first().map(|l| l.dyn_.at) else { return };
        self.root_sv += Sv::new(turn, turn.cross(root_at - centre));
        self.root_w = self.root_sv.ang;
        self.root_v = self.root_sv.lin;
        // A rigid turn adds the same motion to every link, `(δΩ, δΩ × (a − c))` at its reference point `a`: added
        // directly, without the outward pass of `refresh_velocities`.
        for l in &mut self.links {
            l.v += Sv::new(turn, turn.cross(l.dyn_.at - centre));
        }
    }
}

impl Tree {
    /// Whether nothing but gravity acts on the tree from outside through this substep's free motion: no held force
    /// from outside it ([`Tree::held_from_outside`]) and no force or moment applied to a link or a rider.
    pub(crate) fn acted_on_only_by_gravity(&self) -> bool {
        let still = |f: DVec3, m: DVec3| f == DVec3::ZERO && m == DVec3::ZERO;
        !self.held_from_outside
            && self.links.iter().all(|l| still(l.force, l.torque) && l.riders.iter().all(|r| still(r.force, r.torque)))
    }
}

/// The outer product `a bᵀ`.
fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}
