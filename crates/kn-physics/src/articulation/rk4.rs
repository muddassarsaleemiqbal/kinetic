//! Time integration: the classical fourth-order Runge-Kutta method for the smooth dynamics, with the constraint
//! solver's impulses added semi-implicitly afterwards.
//!
//! A chain's mass matrix depends on its configuration, so the semi-implicit Euler method gains energy steadily
//! on a whipping chain (measured: a five-link chain tripled its energy at 4 ms steps). Runge-Kutta's error is
//! fourth order (Hairer, Nørsett & Wanner, *Solving Ordinary Differential Equations I*, section II.1). A substep
//! is split into shorter Runge-Kutta steps while any joint turns faster than [`MAX_TURN`] per step, as a chain's
//! tip does when it whips.

use kn_math::{DQuat, DVec3};

use super::kinematics::{parent_frame, parent_pose};
use super::{JointPos, LinkDynamics, Parent, RootStage, Tree};
use crate::pose::Pose;
use crate::spatial::Sv;

/// The stages' offsets and weights.
const STAGES: [(f64, f64); 4] = [(0.0, 1.0 / 6.0), (0.5, 2.0 / 6.0), (0.5, 2.0 / 6.0), (1.0, 1.0 / 6.0)];
/// The most a joint or a free root may turn in one Runge-Kutta step, in radians (or metres for a slider).
pub(super) const MAX_TURN: f64 = 0.05;
/// The most Runge-Kutta steps in one substep.
pub(super) const MAX_STEPS: u32 = 256;

/// A joint position moved by `d` (a ball's `d` is a rotation vector in the parent joint frame's axes).
fn moved(q: JointPos, d: DVec3) -> JointPos {
    match q {
        JointPos::None => JointPos::None,
        JointPos::Angle(a) => JointPos::Angle(a + d.x),
        JointPos::Travel(t) => JointPos::Travel(t + d.x),
        JointPos::Rot(r) => JointPos::Rot((DQuat::from_scaled_axis(d) * r).normalize()),
    }
}

/// The displacement taking `from` to `to`, the inverse of [`moved`].
fn displacement(from: JointPos, to: JointPos) -> DVec3 {
    match (from, to) {
        (JointPos::Angle(a), JointPos::Angle(b)) | (JointPos::Travel(a), JointPos::Travel(b)) => {
            DVec3::new(b - a, 0.0, 0.0)
        }
        (JointPos::Rot(a), JointPos::Rot(b)) => kn_math::rotation_vector(b * a.inverse()),
        _ => DVec3::ZERO,
    }
}

/// The Lie-algebra rate `θ̇` for an angular velocity `ω` at the displacement `θ` (`R = exp(θ) R₀`, `Ṙ R⁻¹ = [ω]`):
/// `dexp⁻¹_θ(ω) = ω − ½ θ × ω + ¹⁄₁₂ θ × (θ × ω) + O(θ⁴)`. Summing raw angular velocities is only second order on
/// rotations; with this the Runge-Kutta-Munthe-Kaas method keeps fourth order (Munthe-Kaas, "High order
/// Runge-Kutta methods on manifolds", *Applied Numerical Mathematics* 29, 1999; Iserles et al., "Lie-group
/// methods", *Acta Numerica* 9, 2000, section 5).
pub(super) fn dexp_inv(theta: DVec3, w: DVec3) -> DVec3 {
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
            .map(|l| match (parent_pose(&self.links, statics, l.parent), l.joint) {
                (Some(base), Some((_, desc))) => base.compose(&parent_frame(&desc)).rotation,
                _ => DQuat::IDENTITY,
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
    /// `dt = 2θ / (|q̇| + √(|q̇|² + 2 |q̈| θ))`), and never shorter than `h / MAX_STEPS`.
    fn step_length(&self, h: f64, left: f64) -> f64 {
        let longest = |w: f64, a: f64| 2.0 * MAX_TURN / (w + kn_math::det::sqrt(w * w + 2.0 * a * MAX_TURN));
        let dt = self
            .links
            .iter()
            .map(|l| longest(l.qd.length(), l.dyn_.qdd.length()))
            .fold(longest(self.root_w.length(), 0.0), kn_math::det::min);
        let dt = kn_math::det::max(kn_math::det::min(dt, h), h / f64::from(MAX_STEPS));
        // Finish exactly, without leaving a sliver.
        if dt * 1.5 >= left { left } else { dt }
    }

    /// One Runge-Kutta step of `h` from the current state, leaving the tree at the end state. Returns the
    /// articulated quantities of the start configuration, or `None` if the inertia was singular.
    fn rk4_step(&mut self, statics: &[Pose], g: DVec3, h: f64) -> Option<Vec<LinkDynamics>> {
        for l in &mut self.links {
            l.rk.q0 = Some(l.q);
            l.rk.qd0 = l.qd;
            l.rk.sum_qd = DVec3::ZERO;
            l.rk.sum_qdd = DVec3::ZERO;
        }
        let pose0 = self.links.first().map_or(Pose::IDENTITY, |l| l.pose);
        self.root_rk =
            RootStage { start: self.root_rk.start, pose0, w0: self.root_w, v0: self.root_v, ..Default::default() };
        let mut rates = vec![(DVec3::ZERO, DVec3::ZERO); self.links.len()];
        let mut root = (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
        let mut start = Vec::new();
        for (k, &(c, weight)) in STAGES.iter().enumerate() {
            // The stage's displacement in the Lie algebra, for the Munthe-Kaas correction below.
            let theta: Vec<DVec3> = rates.iter().map(|r| r.0 * (c * h)).collect();
            let theta_root = root.1 * (c * h);
            if k > 0 {
                self.stage_state(statics, c * h, &rates, root);
            }
            if !self.articulated_body(statics, g, h) {
                return None;
            }
            if k == 0 {
                start = self.links.iter().map(|l| l.dyn_).collect();
            }
            // A ball's rotation rate in its parent frame's axes: dR/dt = [R_p⁻¹ ω] R.
            let rot = self.parent_rotations(statics);
            for (((l, rate), r), th) in self.links.iter_mut().zip(rates.iter_mut()).zip(&rot).zip(&theta) {
                let qd = if matches!(l.q, JointPos::Rot(_)) { dexp_inv(*th, r.inverse() * l.qd) } else { l.qd };
                *rate = (qd, l.dyn_.qdd);
                l.rk.sum_qd += qd * weight;
                l.rk.sum_qdd += l.dyn_.qdd * weight;
            }
            let a = self.links.first().map_or(Sv::ZERO, |l| l.dyn_.a);
            // The origin is the root's centre of mass: its acceleration is a.lin + ω × v (RBDA eq. 2.40).
            root = (self.root_v, dexp_inv(theta_root, self.root_w), a.lin + self.root_w.cross(self.root_v), a.ang);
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
        Some(start)
    }

    /// Integrates the smooth dynamics over `h`, leaving the tree at the substep's start configuration with the
    /// end velocities, the articulated quantities of the start configuration (for the constraint solver), and
    /// the free motion's displacement kept for [`Tree::integrate_positions`]. Returns `false` if the inertia was
    /// singular.
    pub(crate) fn integrate_free(&mut self, statics: &[Pose], g: DVec3, h: f64) -> bool {
        if self.is_lone() {
            return self.integrate_lone(g, h);
        }
        for l in &mut self.links {
            l.rk.start = Some(l.q);
        }
        self.root_rk.start = self.links.first().map_or(Pose::IDENTITY, |l| l.pose);
        let mut first = None;
        let mut left = h;
        while left > 0.0 {
            let dt = self.step_length(h, left);
            let Some(d) = self.rk4_step(statics, g, dt) else { return false };
            if !self.links.iter().all(|l| l.qd.is_finite()) {
                return false;
            }
            first.get_or_insert(d);
            left -= dt;
        }
        let first = first.unwrap_or_default();
        for (l, d) in self.links.iter_mut().zip(first) {
            if let Some(s) = l.rk.start {
                l.rk.dq = displacement(s, l.q);
                l.q = s;
            }
            l.rk.qd_free = l.qd;
            l.dyn_ = d;
        }
        let start = self.root_rk.start;
        if self.is_free()
            && let Some(r) = self.links.first_mut()
            && r.parent == Parent::Free
        {
            self.root_rk.dx = r.pose.position - start.position;
            self.root_rk.dth = kn_math::rotation_vector(r.pose.rotation * start.rotation.inverse());
            r.pose = start;
        }
        self.root_rk.w_free = self.root_w;
        self.root_rk.v_free = self.root_v;
        self.forward_kinematics(statics);
        self.root_sv = Sv::new(self.root_w, self.root_v);
        self.refresh_velocities();
        true
    }

    /// Puts the tree back at the substep's start configuration, after a failed [`Tree::integrate_free`].
    pub(crate) fn restore_start(&mut self, statics: &[Pose]) {
        for l in &mut self.links {
            if let Some(s) = l.rk.start {
                l.q = s;
            }
        }
        let start = self.root_rk.start;
        if self.is_free()
            && let Some(r) = self.links.first_mut()
        {
            r.pose = start;
        }
        self.forward_kinematics(statics);
    }

    /// Moves the joints and the free root by the free motion's displacement plus what the rows' impulses changed
    /// (`h Δv`), then the link poses.
    pub(crate) fn integrate_positions(&mut self, statics: &[Pose], h: f64) {
        if self.is_free() {
            let rs = self.root_rk;
            self.root_w = self.root_sv.ang;
            self.root_v = self.root_sv.lin;
            if let Some(root) = self.links.first_mut() {
                root.pose.position = rs.start.position + rs.dx + (self.root_v - rs.v_free) * h;
                let turn = rs.dth + (self.root_w - rs.w_free) * h;
                root.pose.rotation = (DQuat::from_scaled_axis(turn) * rs.start.rotation).normalize();
            }
        }
        if self.is_lone() {
            return;
        }
        let rot = self.parent_rotations(statics);
        for (l, r) in self.links.iter_mut().zip(&rot) {
            if let Some(s) = l.rk.start {
                let fix = (l.qd - l.rk.qd_free) * h;
                let fix = if matches!(s, JointPos::Rot(_)) { r.inverse() * fix } else { fix };
                l.q = moved(s, l.rk.dq + fix);
            }
        }
        self.forward_kinematics(statics);
    }

    /// Moves the joints by the response left in `dqd` by [`Tree::propagate`] and the free root by `d_root`, taken
    /// as displacements rather than velocities (a position projection), then the link poses.
    pub(crate) fn displace(&mut self, statics: &[Pose], d_root: Sv) {
        if self.is_lone() {
            if let Some(root) = self.links.first_mut() {
                root.pose.position += d_root.lin;
                root.pose.rotation = (DQuat::from_scaled_axis(d_root.ang) * root.pose.rotation).normalize();
            }
            return;
        }
        if self.is_free()
            && let Some(root) = self.links.first_mut()
        {
            root.pose.position += d_root.lin;
            root.pose.rotation = (DQuat::from_scaled_axis(d_root.ang) * root.pose.rotation).normalize();
        }
        let rot = self.parent_rotations(statics);
        for (l, r) in self.links.iter_mut().zip(&rot) {
            let d = if matches!(l.q, JointPos::Rot(_)) { r.inverse() * l.dyn_.dqd } else { l.dyn_.dqd };
            l.q = moved(l.q, d);
        }
        self.forward_kinematics(statics);
    }

    /// Recomputes the motion subspaces and link velocities at the current configuration, so velocities and
    /// energies read between steps match the poses.
    pub(crate) fn sync_velocities(&mut self, statics: &[Pose]) {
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
