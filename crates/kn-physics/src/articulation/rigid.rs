//! A lone rigid body (a one-link free tree, most of a pile of boxes): integrated and pushed without the
//! articulated machinery, which gives the same answers at many times the cost for a single body.

use kn_math::{DMat3, DQuat, DVec3};

use super::rk4::{MAX_STEPS, MAX_TURN, dexp_inv};
use super::{JointPos, Tree, world_inertia};
use crate::spatial::{Si, Sv};

/// The angular acceleration of a body with principal inertia `ib` (body axes) at rotation `r`, angular velocity
/// `w` and torque `tau` (world): Euler's equations, `I ω̇ = τ − ω × I ω`, in body axes.
fn angular_acceleration(r: DQuat, ib: DVec3, w: DVec3, tau: DVec3) -> DVec3 {
    let inv = r.inverse();
    let (wb, tb) = (inv * w, inv * tau);
    let lb = wb * ib;
    r * ((tb - wb.cross(lb)) / ib)
}

impl Tree {
    /// Whether the tree is a single free body.
    pub(crate) fn is_lone(&self) -> bool {
        self.links.len() == 1 && self.is_free()
    }

    /// [`Tree::integrate_free`] for a lone body: the translation exactly (its acceleration is constant over the
    /// substep), the rotation by Runge-Kutta-Munthe-Kaas on Euler's equations, in steps of at most [`MAX_TURN`].
    pub(crate) fn integrate_lone(&mut self, g: DVec3, h: f64) -> bool {
        let Some(l) = self.links.first_mut() else { return false };
        let start = l.pose;
        let (ib, tau) = (l.inertia, l.torque);
        if !(ib.min_element() > 0.0 && l.mass > 0.0) {
            return false;
        }
        let a = g + l.force / l.mass;
        let (v0, w0) = (self.root_v, self.root_w);
        let mut r = start.rotation;
        let mut w = w0;
        let mut left = h;
        let min_dt = h / f64::from(MAX_STEPS);
        while left > 0.0 {
            let fast = w.length();
            let dt = if fast * left > MAX_TURN { kn_math::det::max(MAX_TURN / fast, min_dt) } else { left };
            let dt = if dt * 1.5 >= left { left } else { dt };
            let k1 = (w, angular_acceleration(r, ib, w, tau));
            let stage = |c: f64, prev: (DVec3, DVec3)| {
                let theta = prev.0 * (c * dt);
                let rs = (DQuat::from_scaled_axis(theta) * r).normalize();
                let ws = w + prev.1 * (c * dt);
                (dexp_inv(theta, ws), angular_acceleration(rs, ib, ws, tau))
            };
            let k2 = stage(0.5, k1);
            let k3 = stage(0.5, k2);
            let k4 = stage(1.0, k3);
            let turn = (k1.0 + (k2.0 + k3.0) * 2.0 + k4.0) * (dt / 6.0);
            r = (DQuat::from_scaled_axis(turn) * r).normalize();
            w += (k1.1 + (k2.1 + k3.1) * 2.0 + k4.1) * (dt / 6.0);
            left -= dt;
        }
        if !w.is_finite() {
            return false;
        }
        let v = v0 + a * h;
        self.root_rk.start = start;
        self.root_rk.dx = v0 * h + a * (0.5 * h * h);
        self.root_rk.dth = kn_math::rotation_vector(r * start.rotation.inverse());
        self.root_rk.v_free = v;
        self.root_rk.w_free = w;
        self.root_v = v;
        self.root_w = w;
        self.root_sv = Sv::new(w, v);
        let principal_inverse = DVec3::ONE / ib;
        self.root_ia_inv =
            Si { aa: world_inertia(start.rotation, principal_inverse), al: DMat3::ZERO, ll: DMat3::IDENTITY / l.mass };
        l.rk.start = Some(JointPos::None);
        l.v = self.root_sv;
        l.dyn_.at = start.position;
        l.dyn_.n = 0;
        l.dyn_.qdd = DVec3::ZERO;
        true
    }

    /// [`Tree::propagate`] for a lone body: `Δv = M⁻¹ p` for the summed spatial impulse `p`.
    pub(crate) fn propagate_lone(&mut self, sources: &[super::Source]) -> Sv {
        let p = sources.iter().fold(Sv::ZERO, |acc, s| match *s {
            super::Source::Link(_, imp) => acc + imp,
            super::Source::Joint(..) => acc,
        });
        let d = self.root_ia_inv.mul_motion(p);
        if let Some(l) = self.links.first_mut() {
            l.dyn_.dv = d;
            l.dyn_.dqd = DVec3::ZERO;
        }
        d
    }
}
