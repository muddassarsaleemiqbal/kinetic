//! Time integration: the classical fourth-order Runge-Kutta method for the smooth dynamics, with the constraint
//! solver's impulses added semi-implicitly afterwards.
//!
//! A chain's mass matrix depends on its configuration, so the semi-implicit Euler method gains energy steadily
//! on a whipping chain (measured: a five-link chain tripled its energy at 4 ms steps). Runge-Kutta's error is
//! fourth order (Hairer, Nørsett & Wanner, *Solving Ordinary Differential Equations I*, section II.1). A substep
//! is split into shorter Runge-Kutta steps while any joint turns faster than [`MAX_TURN`] per step, as a chain's
//! tip does when it whips.

use kn_math::{DQuat, DVec3};

use super::flat::Flat;
use super::kinematics::{parent_frame, parent_pose};
use super::{JointPos, RootStage, Tree};
use kn_body::Pose;
use kn_body::Sv;

/// The stages' offsets and weights.
pub(crate) const STAGES: [(f64, f64); 4] = [(0.0, 1.0 / 6.0), (0.5, 2.0 / 6.0), (0.5, 2.0 / 6.0), (1.0, 1.0 / 6.0)];
/// How far, m/s or rad/s, the first two stages alone may leave a step's rates from what all four give, for a tree that is
/// [`Smooth::Held`]: some of what the solver of its muscles and feet leaves of a contact's velocity itself, 1e-6 m/s (`kn-constraint`,
/// `solve/near.rs`, `NEAR`), and a thousandth of a rad/s².
pub(crate) const HELD: f64 = 4e-6;
/// The most a joint or a free root may turn in one Runge-Kutta step, in radians (or metres for a slider).
pub(super) const MAX_TURN: f64 = 0.05;
/// The most Runge-Kutta steps in one substep.
pub(super) const MAX_STEPS: u32 = 256;
/// The fewest links for which a free tree's step runs branch by branch (`dynamics/branches.rs`): A-monster's crane
/// (1,085) does, scene A's trees (a few hundred) do not, as a step's handful of parallel joins would cost them more
/// than it saves (the `freemotion` spike).
const BRANCH_LINKS: usize = 512;
/// The most a spinning leaf's gyroscopic wobble may turn in one Runge-Kutta step, `ν dt` (see `Tree::step_length`).
const WOBBLE: f64 = 1.2;

/// How a tree's smooth motion is integrated.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Smooth {
    /// By all four stages: what swings, spins or flies keeps its energy by them.
    Free,
    /// By the first two, the midpoint rule, where they leave its rates within [`HELD`] of what four would: a body held up by
    /// springs and dampers on its own joints, whose impulses, solved at the step's end, are of the first order in it.
    Held,
}

/// A joint position moved by `d` (a ball's `d` is a rotation vector in the parent joint frame's axes).
pub(crate) fn moved(q: JointPos, d: DVec3) -> JointPos {
    match q {
        JointPos::None => JointPos::None,
        JointPos::Angle(a) => JointPos::Angle(a + d.x),
        JointPos::Travel(t) => JointPos::Travel(t + d.x),
        JointPos::Rot(r) => JointPos::Rot((DQuat::from_scaled_axis(d) * r).normalize()),
        // Its ball's turn: the slide's travel moves on its own (`slide.rs`).
        JointPos::Bushing { travel, rot } => {
            JointPos::Bushing { travel, rot: (DQuat::from_scaled_axis(d) * rot).normalize() }
        }
    }
}

/// The Lie-algebra rate `θ̇` for an angular velocity `ω` at the displacement `θ` (`R = exp(θ) R₀`, `Ṙ R⁻¹ = [ω]`):
/// `dexp⁻¹_θ(ω) = ω − ½ θ × ω + ¹⁄₁₂ θ × (θ × ω) + O(θ⁴)`. Summing raw angular velocities is only second order on
/// rotations; with this the Runge-Kutta-Munthe-Kaas method keeps fourth order (Munthe-Kaas, "High order
/// Runge-Kutta methods on manifolds", *Applied Numerical Mathematics* 29, 1999; Iserles et al., "Lie-group
/// methods", *Acta Numerica* 9, 2000, section 5).
pub(crate) fn dexp_inv(theta: DVec3, w: DVec3) -> DVec3 {
    let tw = theta.cross(w);
    w - tw * 0.5 + theta.cross(tw) * (1.0 / 12.0)
}

/// A free root's rates: velocity, angular velocity, acceleration and angular acceleration.
type RootRates = (DVec3, DVec3, DVec3, DVec3);

impl Tree {
    /// The rotation of each link's parent joint frame, for turning world rotation vectors into joint axes.
    fn parent_rotations(&self, statics: &[Pose]) -> Vec<DQuat> {
        self.links
            .iter()
            .map(|l| match (&l.joint, parent_pose(&self.links, statics, l.parent)) {
                // Read by a ball's rate alone.
                (Some((_, desc)), Some(base)) if l.q.turns_freely() => base.rotation * desc.frame_parent,
                _ => DQuat::IDENTITY,
            })
            .collect()
    }

    /// [`Tree::parent_rotations`] where a ball joint needs it (its rate is in world axes), each such parent's pose
    /// brought up first ([`Tree::fresh_path`]); the identity for the other joints, which do not read it.
    fn parent_rotations_now(&mut self, statics: &[Pose]) -> Vec<DQuat> {
        (0..self.links.len())
            .map(|i| {
                let Some(l) = self.links.get(i) else { return DQuat::IDENTITY };
                if !l.q.turns_freely() {
                    return DQuat::IDENTITY;
                }
                if let super::Parent::Link(p) = l.parent {
                    self.fresh_path(statics, p);
                }
                let Some(l) = self.links.get(i) else { return DQuat::IDENTITY };
                match (parent_pose(&self.links, statics, l.parent), l.joint) {
                    (Some(base), Some((_, desc))) => base.compose(&parent_frame(&desc)).rotation,
                    _ => DQuat::IDENTITY,
                }
            })
            .collect()
    }

    /// Puts the tree at the step's start state moved by `t` along the given rates.
    fn stage_state(&mut self, statics: &[Pose], t: f64, rates: &[(DVec3, DVec3)], root: RootRates) {
        for (l, &(qd, qdd)) in self.links.iter_mut().zip(rates) {
            if let Some(q0) = l.rk.q0 {
                l.q = moved(q0, qd * t);
            }
            l.qd = l.rk.qd0 + qdd * t;
            if let Some(s) = l.slide.as_deref_mut() {
                l.q = s.at_stage(l.q, l.rk.q0, t);
            }
        }
        if self.is_free() {
            let (v, w, a, alpha) = root;
            let p0 = self.root_rk.pose0;
            if let Some(r) = self.links.first_mut() {
                r.pose.position = p0.position + v * t;
                r.pose.rotation = (DQuat::from_scaled_axis(w * t) * p0.rotation).normalize();
            }
            self.root_v = self.root_rk.v0 + a * t;
            self.root_w = self.root_rk.w0 + alpha * t;
        }
        self.forward_kinematics(statics);
    }

    /// The length of the next Runge-Kutta step, at most `left`: short enough that no joint turns more than
    /// [`MAX_TURN`] at its rate and last acceleration (`|q̇| dt + ½ |q̈| dt² ≤ θ`, so
    /// `dt = 2θ / (|q̇| + √(|q̇|² + 2 |q̈| θ))`), and never shorter than `h / MAX_STEPS`. A leaf spinning on its own
    /// axis ([`crate::Link::spins_on_its_axis`]) is left out: its angle enters no link's dynamics, and two pump
    /// rotors at 150 rad/s split a 532-body machine's free motion three ways (scene A).
    ///
    /// Such a leaf's rate still couples to its carrier through the gyroscopic moment, a wobble of rate `ν`
    /// ([`crate::Link::wobble`]) that the step must resolve: each step is at most `WOBBLE / ν`, its rate taken at the
    /// end of the step from its acceleration. Classical Runge-Kutta's amplification on `iν` is
    /// `|R(iν dt)|² = 1 − x⁶/72 + x⁸/576` (`x = ν dt`), stable to `x = √8`; 1.2 keeps a margin, and the merge of a short
    /// last step below allows 1.8 (spike W, `wheelspin-RESULTS.md`; its free gyroscope precessed within 0.00075 %).
    pub(crate) fn step_length(&self, h: f64, left: f64, (leaves, children): (&[bool], &[usize])) -> f64 {
        let longest = |w: f64, a: f64| 2.0 * MAX_TURN / (w + kn_math::det::sqrt(w * w + 2.0 * a * MAX_TURN));
        let dt = self
            .links
            .iter()
            .zip(leaves.iter().copied().chain(core::iter::repeat(false)))
            .map(|(l, leaf)| {
                if !(leaf && l.spins_on_its_axis()) {
                    let dt = longest(l.qd.length(), l.dyn_.qdd.length());
                    return l
                        .slide
                        .as_ref()
                        .map_or(dt, |s| kn_math::det::min(dt, longest(s.rate.length(), s.acc.length())));
                }
                let carrier = match l.parent {
                    super::Parent::Link(p) => self.links.get(p).map(|c| (c, children.get(p).copied().unwrap_or(1))),
                    super::Parent::Free | super::Parent::World(_) => None,
                };
                let nu = l.wobble(l.qd.length() + left * l.dyn_.qdd.length(), carrier);
                if nu > 0.0 { WOBBLE / nu } else { f64::INFINITY }
            })
            .fold(self.root_step(longest), kn_math::det::min);
        let dt = kn_math::det::max(kn_math::det::min(dt, h), h / f64::from(MAX_STEPS));
        // Finish exactly, without leaving a sliver.
        if dt * 1.5 >= left { left } else { dt }
    }

    /// The longest step a free root's turn allows. A lone free body spinning about its axis of symmetry is bounded by
    /// the turn of that axis and by its nutation's rate `ν` (each step at most `WOBBLE / ν`), not by its spin, whose
    /// angle enters nothing ([`crate::Link::free_turn`]; #81).
    fn root_step(&self, longest: impl Fn(f64, f64) -> f64) -> f64 {
        match self.links.as_slice() {
            [lone] if lone.parent == super::Parent::Free => {
                let (across, nu) = lone.free_turn(self.root_w);
                let wobble = if nu > 0.0 { WOBBLE / nu } else { f64::INFINITY };
                kn_math::det::min(longest(across, 0.0), wobble)
            }
            _ => longest(self.root_w.length(), 0.0),
        }
    }

    /// Whether it is one shaft in the world's bearings that nothing on it reads the angle of: its acceleration is the same all
    /// through a step. It spins on its own axis ([`crate::Link::spins_on_its_axis`]) and is held or driven by moments alone; a
    /// force held on a point beside the axis turns with it, and has another lever at each angle.
    fn turns_evenly(&self) -> bool {
        self.leaning.stops.is_empty()
            && self.held.iter().all(|k| k.force == DVec3::ZERO)
            && self.only_spins()
            && self.links.iter().all(|l| l.damping.is_zero())
    }

    /// Whether it is one shaft in the world's bearings, in balance: nothing it does but turn on its axis, about which its
    /// inertia is the same at every angle.
    pub(crate) fn only_spins(&self) -> bool {
        let [shaft] = self.links.as_slice() else { return false };
        matches!(shaft.parent, super::Parent::World(_)) && shaft.added.is_zero() && shaft.spins_on_its_axis()
    }

    /// A step of `h` of a shaft that turns evenly: the one acceleration taken for all of it, which is what Runge-Kutta's four
    /// stages come to (decisions §1445). Its springs' armature is sized to the substep `substep`, as theirs is.
    fn even_step(&mut self, statics: &[Pose], g: DVec3, h: f64, substep: f64) -> bool {
        for l in &mut self.links {
            l.rk.q0 = Some(l.q);
            l.rk.qd0 = l.qd;
            l.rk.v_damp = None;
        }
        if !self.articulated_body_with(statics, g, (h, substep), Some(crate::dynamics::BALL_CONDITION)) {
            return false;
        }
        for l in &mut self.links {
            let (qd, qdd) = (l.rk.qd0, l.dyn_.qdd);
            l.q = moved(l.q, (qd + qdd * (0.5 * h)) * h);
            l.qd = qd + qdd * h;
        }
        self.forward_kinematics(statics);
        true
    }

    /// One Runge-Kutta step of `h` from the current state, leaving the tree at the end state, its springs' armature
    /// sized to the substep `substep` (`dynamics.rs`, `compliance`). Returns `false` if the inertia was singular.
    fn rk4_step(&mut self, statics: &[Pose], g: DVec3, (h, substep): (f64, f64), smooth: Smooth) -> bool {
        for l in &mut self.links {
            l.rk.q0 = Some(l.q);
            l.rk.qd0 = l.qd;
            l.rk.v_damp = None;
            l.rk.sum_qd = DVec3::ZERO;
            l.rk.sum_qdd = DVec3::ZERO;
            if let Some(s) = l.slide.as_deref_mut() {
                s.begin_step();
            }
        }
        let pose0 = self.links.first().map_or(Pose::IDENTITY, |l| l.pose);
        self.root_rk =
            RootStage { start: self.root_rk.start, pose0, w0: self.root_w, v0: self.root_v, ..Default::default() };
        let mut rates = vec![(DVec3::ZERO, DVec3::ZERO); self.links.len()];
        let mut root = (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
        for (k, &(c, weight)) in STAGES.iter().enumerate() {
            // The stage's displacement in the Lie algebra, for the Munthe-Kaas correction below.
            let theta: Vec<DVec3> = rates.iter().map(|r| r.0 * (c * h)).collect();
            let theta_root = root.1 * (c * h);
            if k > 0 {
                self.stage_state(statics, c * h, &rates, root);
            }
            if !self.leaning_pass(statics, g, (h, substep), weight * h) {
                return false;
            }
            // A ball's rotation rate in its parent frame's axes: dR/dt = [R_p⁻¹ ω] R.
            let rot = self.parent_rotations(statics);
            // How fast anything turns, and how much a joint's acceleration has changed since the stage before.
            let (mut turns, mut change) = (self.root_w.length(), 0.0);
            for (((l, rate), r), th) in self.links.iter_mut().zip(rates.iter_mut()).zip(&rot).zip(&theta) {
                let qd = if l.q.turns_freely() { dexp_inv(*th, r.inverse() * l.qd) } else { l.qd };
                turns = kn_math::det::max(turns, l.v.ang.length());
                change = kn_math::det::max(change, (l.dyn_.qdd - rate.1).length());
                *rate = (qd, l.dyn_.qdd);
                l.rk.sum_qd += qd * weight;
                l.rk.sum_qdd += l.dyn_.qdd * weight;
                if let Some(s) = l.slide.as_deref_mut() {
                    s.record(*r, weight);
                }
            }
            let a = self.links.first().map_or(Sv::ZERO, |l| l.dyn_.a);
            let was = root;
            // The origin is the root's centre of mass: its acceleration is a.lin + ω × v (RBDA eq. 2.40).
            root = (self.root_v, dexp_inv(theta_root, self.root_w), a.lin + self.root_w.cross(self.root_v), a.ang);
            // The midpoint rule's error in a rate over the step is `h³ q̈'' / 24`, its acceleration's second derivative some
            // `ω` times its first, which the two stages give; four times that, since a tree's links turn about one another's turning
            // (three times as much was found on the tests' branched tree at 2.6 rad/s).
            if k == 1 && smooth == Smooth::Held && self.leaning.stops.is_empty() && !self.has_slides() {
                change = [root.2 - was.2, root.3 - was.3].iter().fold(change, |c, d| kn_math::det::max(c, d.length()));
                if h * h * turns * change / 3.0 <= HELD {
                    for (l, rate) in self.links.iter_mut().zip(&rates) {
                        (l.rk.sum_qd, l.rk.sum_qdd) = *rate;
                    }
                    let rs = &mut self.root_rk;
                    (rs.sum_v, rs.sum_w, rs.sum_a, rs.sum_alpha) = root;
                    break;
                }
            }
            let rs = &mut self.root_rk;
            rs.sum_v += root.0 * weight;
            rs.sum_w += root.1 * weight;
            rs.sum_a += root.2 * weight;
            rs.sum_alpha += root.3 * weight;
        }
        for l in &mut self.links {
            if let Some(q0) = l.rk.q0 {
                l.q = moved(q0, l.rk.sum_qd * h);
            }
            l.qd = l.rk.qd0 + l.rk.sum_qdd * h;
            if let Some(s) = l.slide.as_deref_mut() {
                l.q = s.finish_step(l.q, l.rk.q0, h);
            }
        }
        let rs = self.root_rk;
        if self.is_free() {
            if let Some(r) = self.links.first_mut() {
                r.pose.position = rs.pose0.position + rs.sum_v * h;
                r.pose.rotation = (DQuat::from_scaled_axis(rs.sum_w * h) * rs.pose0.rotation).normalize();
            }
            self.root_w = rs.w0 + rs.sum_alpha * h;
            self.root_v = rs.v0 + rs.sum_a * h;
        }
        self.forward_kinematics(statics);
        true
    }

    /// Integrates the smooth dynamics over `h`, leaving the tree at the free motion's end with its velocities and
    /// the articulated quantities there (for the constraint solver, whose rows are built there too), the start kept
    /// for [`Tree::restore_start`]. Returns `false` if the inertia was singular.
    pub fn integrate_free(&mut self, statics: &[Pose], g: DVec3, h: f64) -> bool {
        self.integrate_free_with(statics, g, h, (true, Smooth::Free))
    }

    /// [`Tree::integrate_free`] for a tree held up by springs on its own joints ([`Smooth::Held`]).
    pub fn integrate_held(&mut self, statics: &[Pose], g: DVec3, h: f64) -> bool {
        self.integrate_free_with(statics, g, h, (true, Smooth::Held))
    }

    /// [`Tree::integrate_free`], with the `quick` ways, laid out flat (`flat.rs`) or branch by branch, allowed or not (the tests compare the two), and as it
    /// is `smooth`.
    pub(crate) fn integrate_free_with(
        &mut self,
        statics: &[Pose],
        g: DVec3,
        h: f64,
        (quick, smooth): (bool, Smooth),
    ) -> bool {
        if self.is_lone() {
            return self.integrate_lone(g, h);
        }
        for l in &mut self.links {
            l.rk.start = Some(l.q);
            l.rk.v_start = l.v;
            l.rk.start_at = l.dyn_.at;
            l.rk.pose_start = l.pose;
            l.rk.qd_start = l.qd;
            if let Some(s) = l.slide.as_deref_mut() {
                s.rate_start = s.rate;
            }
        }
        self.root_rk.start = self.links.first().map_or(Pose::IDENTITY, |l| l.pose);
        self.keep_start();
        self.begin_leaning();
        let by_end = self.links.iter().any(|l| l.rk.by_end_rate);
        let leaves = self.leaves();
        let mut children = vec![0_usize; self.links.len()];
        for l in &self.links {
            if let super::Parent::Link(p) = l.parent
                && let Some(c) = children.get_mut(p)
            {
                *c += 1;
            }
        }
        let plain = self.leaning.stops.is_empty() && !by_end && self.links.len() < BRANCH_LINKS && !self.only_spins();
        if quick
            && plain
            && let Some(flat) = Flat::of(self, statics, g, h)
        {
            return self.integrate_flat(flat, h, (&leaves, &children), smooth);
        }
        let mut left = h;
        while left > 0.0 {
            let dt = self.step_length(h, left, (&leaves, &children));
            // A step ends where a bushing's snubber is met (`meeting.rs`).
            let least = kn_math::det::min(h / f64::from(MAX_STEPS), dt);
            let dt = self.next_meeting(statics, dt).map_or(dt, |met| kn_math::det::max(met, least));
            // A large free tree's single step runs branch by branch, bit for bit the same (`dynamics/branches.rs`).
            // A step it declines or that fails is left at its start for the serial path, with the same `dt`.
            // A bushing's slide is the serial path's alone, and so are a joint leaning on its stop (`lean.rs`) and a
            // tree with a joint moved by its end rate, which ends its free motion by `end_rate_positions` (the
            // branch-by-branch step leaves it out).
            if quick
                && dt == h
                && !by_end
                && self.links.len() >= BRANCH_LINKS
                && self.is_free()
                && !self.has_slides()
                && self.leaning.stops.is_empty()
                && self.branch_step(g, h)
            {
                return true;
            }
            let stepped = if self.turns_evenly() {
                self.even_step(statics, g, dt, h)
            } else {
                self.rk4_step(statics, g, (dt, h), smooth)
            };
            if !stepped
                || !self.links.iter().all(|l| l.qd.is_finite() && l.slide.as_ref().is_none_or(|s| s.rate.is_finite()))
            {
                self.end_leaning(h);
                return false;
            }
            left -= dt;
        }
        self.end_leaning(h);
        if by_end {
            self.end_rate_positions(statics, h);
        }
        for l in &mut self.links {
            l.rk.qd_free = l.qd;
            l.rk.rot_free = l.pose.rotation;
            if let Some(s) = l.slide.as_deref_mut() {
                s.rate_free = s.rate;
            }
        }
        self.root_rk.w_free = self.root_w;
        self.root_rk.v_free = self.root_v;
        // The rows are solved here, at the free motion's end, where these velocities are: read through the start's
        // lever arms they were not the links' velocities, and on a whipping chain the rows drove the wrong ones to
        // zero (`kn-physics` test `a_chain_sliding_off_a_bar_keeps_its_energy`).
        if !self.articulated_body(statics, g, h) {
            return false;
        }
        self.refresh_velocities();
        for l in &mut self.links {
            l.rk.w_free = l.v.ang;
        }
        true
    }

    /// Ends the free motion of each joint marked [`Stage::by_end_rate`] at `q_start + h q̇` instead of where the
    /// Runge-Kutta step took it, a marked free root likewise, and the links' poses with them. The solve's change in its rate then moves it on from
    /// there (`integrate_positions`), so the substep moves it by `h` times its end rate, and the rows, built at the
    /// free motion's end, see where it will be (`kn-constraint`, `drift.rs`). Clears the marks.
    fn end_rate_positions(&mut self, statics: &[Pose], h: f64) {
        if self.is_free() {
            let (w, v, start) = (self.root_w, self.root_v, self.root_rk.start);
            if let Some(r) = self.links.first_mut().filter(|r| r.rk.by_end_rate) {
                r.pose.position = start.position + v * h;
                r.pose.rotation = (DQuat::from_scaled_axis(w * h) * start.rotation).normalize();
            }
        }
        for l in &mut self.links {
            if core::mem::take(&mut l.rk.by_end_rate)
                && let Some(start @ (JointPos::Angle(_) | JointPos::Travel(_) | JointPos::Rot(_))) = l.rk.start
            {
                l.q = moved(start, l.qd * h);
            }
        }
        self.forward_kinematics(statics);
    }

    /// Puts the tree back at the substep's start configuration, after a failed [`Tree::integrate_free`].
    pub fn restore_start(&mut self, statics: &[Pose]) {
        for l in &mut self.links {
            if let Some(s) = l.rk.start {
                l.q = s;
            }
            if let Some(s) = l.slide.as_deref_mut() {
                s.rate = s.rate_start;
            }
            l.rk.by_end_rate = false;
        }
        let start = self.root_rk.start;
        if self.is_free()
            && let Some(r) = self.links.first_mut()
        {
            r.pose = start;
        }
        self.forward_kinematics(statics);
    }

    /// Moves the joints and the free root on from the free motion's end by what the rows' impulses changed
    /// (`h Δv`), then the link poses.
    pub fn integrate_positions(&mut self, statics: &[Pose], h: f64) {
        self.root_w = self.root_sv.ang;
        self.root_v = self.root_sv.lin;
        let rs = self.root_rk;
        if self.is_lone() {
            if let Some(root) = self.links.first_mut() {
                root.pose.position = rs.start.position + rs.dx + (self.root_v - rs.v_free) * h;
                let turn = rs.dth + (self.root_w - rs.w_free) * h;
                root.pose.rotation = (DQuat::from_scaled_axis(turn) * rs.start.rotation).normalize();
            }
            return;
        }
        if self.is_free()
            && let Some(root) = self.links.first_mut()
        {
            root.pose.position += (self.root_v - rs.v_free) * h;
            let turn = (self.root_w - rs.w_free) * h;
            root.pose.rotation = (DQuat::from_scaled_axis(turn) * root.pose.rotation).normalize();
        }
        let rot = self.parent_rotations(statics);
        for (l, r) in self.links.iter_mut().zip(&rot) {
            if l.rk.start.is_some() {
                let fix = (l.qd - l.rk.qd_free) * h;
                let fix = if l.q.turns_freely() { r.inverse() * fix } else { fix };
                l.q = moved(l.q, fix);
                if let Some(s) = l.slide.as_deref() {
                    l.q = crate::slide::slid(l.q, r.inverse() * ((s.rate - s.rate_free) * h));
                }
            }
        }
        self.forward_kinematics(statics);
        for l in &mut self.links {
            l.rk.rot_moved = l.pose.rotation;
        }
    }

    /// [`Tree::displace`] without the link poses: each link is left stale (the free root, moved directly, is not),
    /// for [`Tree::fresh_path`] to bring up the links a reader needs and [`Tree::refresh_poses`] the rest. A
    /// projection's blocks each read their own rows' links only, and the whole tree's poses once a block were a pass
    /// over every link for each of scene A's twelve blocks.
    pub fn displace_joints(&mut self, statics: &[Pose], d_root: Sv) {
        if self.is_lone() {
            self.displace(statics, d_root);
            return;
        }
        // A ball's displacement is in world axes at the poses it was found at, before this one moves anything.
        let rot = self.parent_rotations_now(statics);
        if self.is_free()
            && let Some(root) = self.links.first_mut()
        {
            root.pose.position += d_root.lin;
            root.pose.rotation = (DQuat::from_scaled_axis(d_root.ang) * root.pose.rotation).normalize();
        }
        for (l, r) in self.links.iter_mut().zip(&rot) {
            let d = if l.q.turns_freely() { r.inverse() * l.dyn_.dqd } else { l.dyn_.dqd };
            l.q = moved(l.q, d);
            if let Some(s) = l.slide.as_deref() {
                l.q = crate::slide::slid(l.q, r.inverse() * s.dqd);
            }
        }
        let free = self.is_free();
        self.stale.clear();
        self.stale.resize(self.links.len(), true);
        if let (true, Some(root)) = (free, self.stale.first_mut()) {
            *root = false;
        }
    }

    /// Moves the joints by the response left in `dqd` by [`Tree::propagate`] and the free root by `d_root`, taken
    /// as displacements rather than velocities (a position projection), then the link poses.
    pub fn displace(&mut self, statics: &[Pose], d_root: Sv) {
        if self.is_lone() {
            if let Some(root) = self.links.first_mut() {
                root.pose.position += d_root.lin;
                root.pose.rotation = (DQuat::from_scaled_axis(d_root.ang) * root.pose.rotation).normalize();
            }
            return;
        }
        // A ball's displacement is in world axes at the poses it was found at, before this one moves anything: read
        // after the free root's move, a ball hung from the root was turned in the root's new frame, the others in
        // their parents' old ones.
        let rot = self.parent_rotations(statics);
        if self.is_free()
            && let Some(root) = self.links.first_mut()
        {
            root.pose.position += d_root.lin;
            root.pose.rotation = (DQuat::from_scaled_axis(d_root.ang) * root.pose.rotation).normalize();
        }
        for (l, r) in self.links.iter_mut().zip(&rot) {
            let d = if l.q.turns_freely() { r.inverse() * l.dyn_.dqd } else { l.dyn_.dqd };
            l.q = moved(l.q, d);
            if let Some(s) = l.slide.as_deref() {
                l.q = crate::slide::slid(l.q, r.inverse() * s.dqd);
            }
        }
        self.forward_kinematics(statics);
    }

    /// Recomputes the motion subspaces and link velocities at the current configuration, so velocities and
    /// energies read between steps match the poses.
    pub fn sync_velocities(&mut self, statics: &[Pose]) {
        self.root_sv = Sv::new(self.root_w, self.root_v);
        for i in 0..self.links.len() {
            let (sub, n) = self.motion_subspace(i, statics);
            if let Some(l) = self.links.get_mut(i) {
                l.dyn_.at = l.pose.position;
                l.dyn_.s = sub;
                l.dyn_.n = n;
            }
        }
        self.refresh_velocities();
    }
}

#[cfg(test)]
mod tests;
