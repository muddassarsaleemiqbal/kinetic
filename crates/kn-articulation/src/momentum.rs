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
//! refinement from the rates as they stand, to convergence, without the balls' conditioning armature (`Tree::move_to`),
//! so no joint the momenta do not move is dragged.
//!
//! **A free tree's momentum about its centre of mass is not kept by the move alone** (issue #91). Each link's momentum
//! is held about its own centre, which moves on by `h Δv`, so the total about the tree's centre changes by
//! `h Σ (Δvᵢ − ΔV) × mᵢ vᵢ`, and the projection's moves and the gyroscopic term below change it again: a hinge striking
//! its stop lost 3.1e-4 of it at the impact, a ball-jointed triangle whose loop works up to 1.2e-5 a step, a pair
//! spinning on a slider's stop 8.6e-4 on its first substep there (at one substep a step; as `h²`). The rows are solved
//! at the free motion's end, where their impulses are moment-free, while the positions move on as from the substep's
//! start; symplectic Euler and SHAKE keep the momentum map exactly only when the constraint forces act along the
//! Jacobian at the configuration the step starts from (Leimkuhler & Reich, *Simulating Hamiltonian Dynamics*, 2004,
//! sections 4.3 and 7.2; Marsden & West, *Acta Numerica* 10, 2001, section 1.3). Carrying the tree's generalized momenta
//! through the move instead (`J` at the free motion's end) kept the momentum to 6e-6 at the stop, but the chains then
//! gained energy (a fifty-link chain 304 J in 410 steps): `½ pᵀ M⁻¹ p` is not bounded once `p` is held while `M` changes
//! (branch `exp/canonical-remap`, decisions §36). So a tree that nothing outside acts on but gravity is given its
//! momentum and its centre's flight back from the substep's start, as the least rigid turn that carries the difference,
//! one that spins no link whose spin nothing can change (`closed.rs`, decisions §159). A tree acted on from outside
//! keeps the move's error, which its outside loads' own changes of momentum swamp.
//!
//! Holding each link's momentum about a fixed point instead (`L + (c_free − c_moved) × p`) keeps the total too, but
//! puts `h Δvᵢ × mᵢ vᵢ` into each link's spin: a wheel rolling at `u` on a contact that holds its weight (`Δv = g h`)
//! spins up by `h² g u / k²` a substep (its radius of gyration `k`), about 5 rad/s² at 10 m/s, and ten tests broke.
//!
//! **Which turn, and in which axes** (issue #86). Held fixed in world axes through a turn `δ`, a link's angular
//! momentum `L` reads in its own axes as `L + L × δ`: Euler's gyroscopic term `L × ω` (Goldstein, *Classical
//! Mechanics*, 3rd ed., section 5.6) for the part of the turn the solve's change of velocity made, `δ = h Δω`, which is
//! right, but only half of it. The step's term is `h (L × ω − L_free × ω_free) = h (L × Δω + ΔL × ω_free)`, and the
//! free motion took neither part; the missing `h ΔL × ω_free`, `ΔL` turned back through the free motion's turn, is
//! added here. Without it a round body (`I₁ = I₂`) loaded only through its axis gained spin about it at
//! `h I₁ Δω · (a × ω_free)` a substep, where it must keep its spin exactly (`I₃ ω̇₃ = 0`); a ball-eyed cylinder in a
//! steering loop reached 2.1e-6 rad/s in 10 s, and scene A's slender cylinders 0.08 rad/s. It is added as that turn
//! itself, by Rodrigues' formula, not its first order, and so keeps `|ΔL|`: a shaft spinning on its own axis splits no
//! step (`kn-physics`, `step.rs`, `turning`), so its free turn can be several radians a substep, and the first order's
//! `|ΔL| ω h` multiplied each change of its other rates by `ω h`; a 0.33 kg rod rolling at 2,000 rad/s (8 rad a
//! substep) under a 6 g block gained 100 J at a bounce and 1.6e5 J at the next (#43). The position projection's turn is
//! no motion at all, only a correction, so the momentum turns with the link through it: its value in the link's own
//! axes is kept, and a correction makes no gyroscopic exchange.
//!
//! **A round link's spin about its own axis is kept exactly** (#43). The two halves of the step's term are each first
//! order in the turn, and their sum keeps a round link's spin about its axis only to that order: at `h |ω| ≈ 0.7` rad a
//! substep, `ΔL` turned back about a free turn that leans off the axis leaks a share of the solve's change across the
//! axis into the spin about it, and a 5 mm rod's moment about its axis is 500 times smaller than across it. Fuzz seed
//! 100416's 0.125 kg loop rod went from 98 to 1,310 rad/s about its axis in one substep, and seed 100084's reached
//! 9,000 rad/s. A round link (two principal moments the same) has `I₃ ω̇₃ = (I₁ − I₂) ω₁ ω₂ = 0` (Goldstein, *Classical
//! Mechanics*, 3rd ed., section 5.6), and `L · a` along its axis `a` is constant while nothing applies a moment about
//! it, whatever it turns through: `d(L · a)/dt = a · (L × ω) = 0`. So its momentum's component along its axis after
//! the turn is set to the one the solve left along its axis at the free motion's end, the solve's own moments about
//! it included. A link with added inertia is left as it is: its momentum is not its own.
//!
//! **The springs' armature** (#43). The free motion moves a sprung joint with its armature `A = ¼ H² k` on its
//! coordinates (`dynamics.rs`, `compliance`): its rate carries momentum `A q̇` the links' momenta do not hold. Held in
//! the bare metric, the solve was free to change that rate at no cost, and a 0.25 g pin on a ball sprung at 4e8 N·m/rad
//! under a tumbling plate had its rate set afresh each substep, its spin pumped from 7e3 to 1e7 rad/s in four substeps
//! until the tree faulted. So the solve is of `(M + A) q̇ = Jᵀ p + A q̇₀` ([`Tree::move_to`]): the momenta held in the
//! mass the free motion moved them with, the springs' share too; a joint with no spring is as before. The armature lent to a light link (`stiff.rs`) is held with them.

use kn_body::{Pose, Sv};
use kn_math::{DVec3, det};

use super::flat::Flat;
use super::response::Source;
use super::rk4::Smooth;
use super::{Link, Parent, Tree};
use crate::joint::JointKind;

impl Tree {
    /// Sets the rates and the free root's velocity to keep the links' momenta, read from their velocities as the
    /// constraint solver left them, through the move to the current configuration.
    ///
    /// How it is `smooth` says how far the solve is refined: to the last bit, or, for a body its muscles hold up, until what is left is
    /// [`ENOUGH`] of what the move changed.
    pub fn keep_momenta(&mut self, statics: &[Pose], g: DVec3, h: f64, smooth: Smooth) {
        // A shaft in the world's bearings has its momentum by its rate alone, at any angle: kept already.
        if self.is_lone() || self.links.is_empty() || self.only_spins() {
            return;
        }
        let (momenta, held) = self.momenta_kept(g, h);
        // The articulated inertias of the new configuration with those armatures and nothing else: with no step
        // the dampers and drives add no implicit armature (`h c`), which would take their damping out of the motion
        // again. Its pass also reads the links' velocities there at the rates as they stand.
        let enough = if smooth == Smooth::Held { ENOUGH } else { 0.0 };
        if let Some(flat) = Flat::again(self, statics, g, h) {
            // A body that its muscles hold up takes its next step's length without this one's last accelerations (`rk4.rs`, `step_length`).
            self.settle_flat(flat, (&momenta, &held), enough, smooth == Smooth::Free);
        } else if self.articulated_body_with(statics, g, (0.0, h), Some(0.0)) {
            self.move_to(&momenta, &held, enough);
        }
    }

    /// The links' momenta to be kept through the move, each about its link's centre, and each joint's armature with the rates it is held at.
    pub(crate) fn momenta_kept(&mut self, g: DVec3, h: f64) -> (Vec<Sv>, Vec<(f64, DVec3)>) {
        let mut momenta: Vec<Sv> = self
            .links
            .iter()
            .map(|l| {
                let inertia = l.central_inertia(l.rk.rot_free);
                let at_free = inertia.aa;
                let p = inertia.mul_motion(l.v);
                // The half of the step's gyroscopic term that holding `L` through the solve's turn leaves out: the
                // solve's change `ΔL` turned back through the free motion's turn (module documentation).
                let dl = at_free * (l.v.ang - l.rk.w_free);
                let gyro = turned(dl, l.rk.w_free * -h) - dl;
                let mut held = p.ang + gyro;
                // A round link keeps its spin about its own axis through the turn exactly (module documentation).
                if let Some(axis) = round_axis(l) {
                    let (free, moved) = (l.rk.rot_free * axis, l.rk.rot_moved * axis);
                    held += moved * (p.ang.dot(free) - held.dot(moved));
                }
                // Through the projection's turn, `L` turns with the link.
                let turn = l.pose.rotation * l.rk.rot_moved.inverse();
                Sv::new(turn * held, p.lin)
            })
            .collect();
        // A closed tree's centre and totals, from the substep's start (`closed.rs`).
        self.close_momenta(&mut momenta, g, h);
        // Each joint's armature and its rates before the move: the free motion's mass carries it (a spring's `¼ h² k`,
        // `dynamics.rs`, `compliance`, and the geometric stiffness's, `stiff.rs`), so its share of the momenta is held too.
        let held: Vec<(f64, DVec3)> = self
            .links
            .iter()
            .map(|l| {
                let spring = l.joint.map_or(0.0, |(_, desc)| super::dynamics::spring_armature(&desc, h));
                (spring + l.dyn_.geometric, carried(l))
            })
            .collect();
        (momenta, held)
    }

    /// Moves its rates and free root's velocity, from where they stand, to the motion its joints allow closest, in its
    /// mass matrix's metric, to the links' momenta `p`, each about its link's centre of mass at the present pose:
    /// `q̇ = M⁻¹ Jᵀ p`, the tree's response to the momenta applied as impulses at rest (Featherstone, *Rigid Body
    /// Dynamics Algorithms*, 2008, section 7.3). It is a perfectly inelastic impact through its joints: their impulses
    /// are internal, so a free tree's linear and angular momentum are kept, and its kinetic energy is no more than the
    /// links' own and their joints' armatures' together.
    pub fn take_momenta(&mut self, statics: &[Pose], p: &[Sv]) {
        if self.is_lone() || self.links.is_empty() {
            return;
        }
        // The geometric stiffness's armature goes on turning as it did (`stiff.rs`): with the springs' step next to nothing, theirs is not in it.
        let held: Vec<(f64, DVec3)> = self.links.iter().map(|l| (l.dyn_.geometric, l.qd)).collect();
        if self.articulated_body_with(statics, DVec3::ZERO, (0.0, f64::MIN_POSITIVE), Some(0.0)) {
            self.move_to(p, &held, 0.0);
        }
    }

    /// Solves `M q̇ = Jᵀ p` in the configuration whose articulated inertias were just found, by iterative refinement
    /// from the rates as they stand: `q̇ += M⁻¹ Jᵀ (p − I v)`, each with the links' velocities `v` at the rates so far
    /// (Higham, *Accuracy and Stability of Numerical Algorithms*, 2nd ed., 2002, chapter 12), until what is left no
    /// longer halves (Moler, "Iterative refinement in floating point", *J. ACM* 14(2), 1967), at most [`REFINE`]
    /// solves. A solve whose answer leaves more than the one before is undone.
    ///
    /// The articulated pass here carries no ball conditioning floor (`dynamics.rs`, `BALL_CONDITION`): with it the
    /// iteration's error matrix is `(M + A)⁻¹ A`, its eigenvalues `μ / (1 + μ)` for `A x = μ M x`, and a slender link
    /// under a heavy load on balls has `μ` of 0.5 to 14 about its own axis (a rope's segment under a 10 t hook, a
    /// 5 mm rod under a tonne), so three solves left 4 % to 81 % of each change of its carrier's spin in its own (the
    /// round 20 review, finding 4). Without it each solve's error is its rounding, `κ ε` for the ball's inertia's
    /// condition `κ`: a 5 mm rod under a tonne has `κ ≈ 2e9`, a solve leaving 1e-7 of what was left.
    ///
    /// `held` gives each joint's armature `A` and its rates `q̇₀` before the move, or is empty: the solve is then of
    /// `(M + A) q̇ = Jᵀ p + A q̇₀`, the momenta held in the mass the free motion moved them with, each spring's share
    /// of its joint's rate kept.
    ///
    /// It is refined until what is left is `enough` of what there was, or as far as rounding lets it.
    pub(super) fn move_to(&mut self, p: &[Sv], held: &[(f64, DVec3)], enough: f64) {
        let (mut last, mut first) = (f64::INFINITY, f64::INFINITY);
        // The rates before the last solve: the joints', the free root's, and the bushings' slides' in link order.
        let mut kept: (Vec<DVec3>, Sv, Vec<DVec3>) = (Vec::new(), Sv::ZERO, Vec::new());
        // Each solve is checked by the next pass's residual, the last one too (the round 21 review, nit: the last
        // solve was applied unchecked).
        for solve in 0..=REFINE + 1 {
            let lack: Vec<Sv> = self.links.iter().zip(p).map(|(l, &m)| m - l.momentum()).collect();
            let springs: Vec<DVec3> = self.links.iter().zip(held).map(|(l, &(a, qd))| (qd - l.qd) * a).collect();
            let left = self.generalized(&lack, &springs);
            if solve > 0 && left > last {
                // The last solve made it worse: its rounding passed what it corrected. Back to before it.
                for (l, &qd) in self.links.iter_mut().zip(&kept.0) {
                    l.qd = qd;
                }
                for (s, &rate) in self.links.iter_mut().filter_map(|l| l.slide.as_deref_mut()).zip(&kept.2) {
                    s.rate = rate;
                }
                if self.is_free() {
                    self.root_sv = kept.1;
                    self.root_w = kept.1.ang;
                    self.root_v = kept.1.lin;
                }
                self.refresh_velocities();
                return;
            }
            if solve == 0 {
                first = left;
            }
            if left == 0.0 || left > 0.5 * last || solve > REFINE || left <= enough * first && solve > 0 {
                return;
            }
            last = left;
            kept.0.clear();
            kept.0.extend(self.links.iter().map(|l| l.qd));
            kept.1 = self.root_sv;
            kept.2.clear();
            kept.2.extend(self.links.iter().filter_map(|l| l.slide.as_ref().map(|s| s.rate)));
            let lack: Vec<Source> = lack
                .into_iter()
                .enumerate()
                .map(|(i, m)| Source::Link(i, m))
                .chain(
                    springs
                        .into_iter()
                        .enumerate()
                        .filter(|(_, u)| *u != DVec3::ZERO)
                        .map(|(i, u)| Source::Joint(i, u)),
                )
                .collect();
            let d_root = self.propagate(&lack);
            if self.is_free() {
                self.root_sv += d_root;
                self.root_w = self.root_sv.ang;
                self.root_v = self.root_sv.lin;
            }
            for l in &mut self.links {
                l.qd += l.dyn_.dqd;
                if let Some(s) = l.slide.as_deref_mut() {
                    s.rate += s.dqd;
                }
            }
            self.refresh_velocities();
        }
    }
}

impl Tree {
    /// The largest component of `Jᵀ f`, the generalized impulse the links' impulses `f` (each about its link's centre
    /// of mass) put on the joints and the free root: what a solve of the momenta has left to move. A link's momentum
    /// the joints do not allow (across a hinge's axis) is no part of it.
    ///
    /// `joint` adds generalized impulses on the joints' own coordinates (the springs' share, [`Tree::move_to`]), by
    /// link, or is empty.
    fn generalized(&self, f: &[Sv], joint: &[DVec3]) -> f64 {
        let mut sum: Vec<Sv> = f.to_vec();
        let mut most: f64 = 0.0;
        for i in (0..self.links.len()).rev() {
            let (Some(l), Some(&fi)) = (self.links.get(i), sum.get(i)) else { continue };
            let dy = &l.dyn_;
            match l.parent {
                Parent::Free => most = det::max(det::max(most, fi.ang.length()), fi.lin.length()),
                Parent::World(_) | Parent::Link(_) => {
                    let u = super::dynamics::ut(&dy.s, fi) + joint.get(i).copied().unwrap_or(DVec3::ZERO);
                    for k in [u.x, u.y, u.z].iter().take(dy.n) {
                        most = det::max(most, k.abs());
                    }
                    // A bushing's slide's share, `S_tᵀ f`: the force along its three axes (`slide.rs`).
                    if l.slide.is_some() {
                        let t = fi.lin;
                        most = det::max(det::max(det::max(most, t.x.abs()), t.y.abs()), t.z.abs());
                    }
                }
            }
            if let Parent::Link(p) = l.parent
                && let Some(at) = self.links.get(p).map(|pl| pl.dyn_.at)
                && let Some(slot) = sum.get_mut(p)
            {
                *slot += fi.shift_force(dy.at - at);
            }
        }
        most
    }
}

/// The most solves of the momenta's refinement after its first (`Tree::move_to`); it stops sooner once what is left no
/// longer halves, two or three in all for a tree of any conditioning the engine allows.
pub(crate) const REFINE: usize = 7;

/// What a body held up by its muscles is refined to, of what its move changed: the first solve leaves its rounding, some 1e-13.
const ENOUGH: f64 = 1e-9;

impl Link {
    /// Its momentum about its centre of mass, as it moves now, in world axes: `(I ω, m v)`.
    #[must_use]
    pub fn momentum(&self) -> Sv {
        let v = self.v.point_velocity(self.pose.position - self.dyn_.at);
        self.central_inertia(self.pose.rotation).mul_motion(Sv::new(self.v.ang, v))
    }
}

/// The rates its joint's armature is held at through the turn. A ball's are a relative angular velocity in world axes, and its armature the same about every
/// axis: held in those axes it keeps its momentum. A round link's part along its own axis turns with it as its own momentum does (module documentation): held
/// where the axis was, a spin of `ω` lost `ω δ² / 2` of itself in a turn `δ` of it.
fn carried(l: &Link) -> DVec3 {
    if !matches!(l.joint, Some((_, desc)) if matches!(desc.kind, JointKind::Ball)) {
        return l.qd;
    }
    let mut held = l.qd;
    if let Some(axis) = round_axis(l) {
        let (free, moved) = (l.rk.rot_free * axis, l.rk.rot_moved * axis);
        held += moved * (l.qd.dot(free) - held.dot(moved));
    }
    l.pose.rotation * l.rk.rot_moved.inverse() * held
}

/// The axis of a round link in its own axes, the principal axis whose other two moments are the same (not all three):
/// `None` for any other, and for one with added inertia, whose momentum is not its own.
fn round_axis(l: &Link) -> Option<DVec3> {
    let i = l.inertia;
    let scale = det::max(i.x, det::max(i.y, i.z));
    let same = |a: f64, b: f64| (a - b).abs() <= 1e-9 * scale;
    if !l.added.is_zero() || (same(i.x, i.y) && same(i.y, i.z)) {
        return None;
    }
    if same(i.y, i.z) {
        Some(DVec3::X)
    } else if same(i.x, i.z) {
        Some(DVec3::Y)
    } else if same(i.x, i.y) {
        Some(DVec3::Z)
    } else {
        None
    }
}

/// `x` turned by the rotation vector `theta`, by Rodrigues' formula (Goldstein, *Classical Mechanics*, 3rd ed., section
/// 4.7); `x + theta × x` to first order.
fn turned(x: DVec3, theta: DVec3) -> DVec3 {
    let t = theta.length();
    if t < 1e-9 {
        return x + theta.cross(x);
    }
    let k = theta / t;
    let (sin, cos) = det::sin_cos(t);
    x * cos + k.cross(x) * sin + k * (k.dot(x) * (1.0 - cos))
}
