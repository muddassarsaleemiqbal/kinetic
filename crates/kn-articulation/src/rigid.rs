//! A lone rigid body (a one-link free tree, most of a pile of boxes): integrated and pushed without the
//! articulated machinery, which gives the same answers at many times the cost for a single body.

use kn_math::{DMat3, DQuat, DVec3};

use super::rk4::{MAX_STEPS, MAX_TURN, dexp_inv};
use super::{JointPos, Tree, world_inertia};
use kn_body::{Si, Sv};

/// The moment at rotation `r` of forces fixed in world through points fixed in the body, given as `P = Σ r_i F_iᵀ` (each
/// point `r_i` from the centre of mass in body axes, each force `F_i` in world): `Σ (R r_i) × F_i`, the axial vector
/// of `R P`, `(A₂₃ − A₃₂, A₃₁ − A₁₃, A₁₂ − A₂₁)` for `A = R P`.
#[must_use]
pub fn lever_moment(r: DQuat, p: &DMat3) -> DVec3 {
    let a = DMat3::from_quat(r) * *p;
    let (x, y, z) = (a.x_axis, a.y_axis, a.z_axis);
    // Column-major: column `j`'s part `i` is `A_ij`, so `A₂₃` is `z.y` and `A₃₂` is `y.z`.
    DVec3::new(z.y - y.z, x.z - z.x, y.x - x.y)
}

/// The angular acceleration of a body with principal inertia `ib` (body axes) at rotation `r`, angular velocity
/// `w`, torque `tau` (world) and forces at points of the body `levers` ([`lever_moment`]): Euler's equations,
/// `I ω̇ = τ − ω × I ω`, in body axes.
fn angular_acceleration(r: DQuat, ib: DVec3, w: DVec3, (tau, levers): (DVec3, &DMat3)) -> DVec3 {
    let inv = r.inverse();
    let tau = if *levers == DMat3::ZERO { tau } else { tau + lever_moment(r, levers) };
    let (wb, tb) = (inv * w, inv * tau);
    let lb = wb * ib;
    r * ((tb - wb.cross(lb)) / ib)
}

/// A lone rigid body's state for its free motion.
#[derive(Clone, Copy, Debug)]
pub struct Rigid {
    /// Its orientation.
    pub rotation: DQuat,
    /// Its mass.
    pub mass: f64,
    /// Principal central inertia, body axes.
    pub inertia: DVec3,
    /// Force through the centre of mass and moment, world.
    pub force: DVec3,
    /// Moment, world.
    pub torque: DVec3,
    /// Forces fixed in world through points fixed in the body, as `Σ r_i F_iᵀ` ([`lever_moment`]): their moment turns
    /// with the body through the step, as a composite's rider's force does (its sum is in `force`).
    pub levers: DMat3,
    /// Centre-of-mass velocity and angular velocity, world.
    pub v: DVec3,
    /// Angular velocity, world.
    pub w: DVec3,
}

/// A lone body's free motion over a substep.
#[derive(Clone, Copy, Debug)]
pub struct FreeMotion {
    /// The centre of mass's displacement and the turn (a rotation vector, world).
    pub dx: DVec3,
    /// The turn, a rotation vector, world.
    pub dth: DVec3,
    /// The velocities it ends with.
    pub v: DVec3,
    /// The angular velocity it ends with.
    pub w: DVec3,
    /// The inverse central inertia in world axes at the start.
    pub inv_inertia: DMat3,
}

/// A lone body's free motion over `h`: the translation exactly (its acceleration is constant over the substep),
/// the rotation by Runge-Kutta-Munthe-Kaas on Euler's equations, in steps of at most [`MAX_TURN`]. `None` for a
/// body without mass or inertia, one turning too fast to integrate, or one whose motion is no longer finite (a load
/// so large its velocity overflows: issue #44).
pub fn free_motion(body: &Rigid, g: DVec3, h: f64) -> Option<FreeMotion> {
    let (ib, tau, levers) = (body.inertia, body.torque, body.levers);
    if !(ib.min_element() > 0.0 && body.mass > 0.0) {
        return None;
    }
    let a = g + body.force / body.mass;
    let (v0, w0) = (body.v, body.w);
    let start = body.rotation;
    let mut r = start;
    let mut w = w0;
    // A body whose inertia is the same about every axis (a cube, a sphere) with no torque on it keeps its angular
    // velocity exactly (Euler's equations: `ω × I ω` is zero when `I` is a multiple of the identity), so its turn
    // is `ω h` in closed form, as Runge-Kutta would find it, at a fraction of the cost.
    let still_spin = tau == DVec3::ZERO && levers == DMat3::ZERO && ib.x == ib.y && ib.y == ib.z;
    let mut left = if still_spin { 0.0 } else { h };
    let min_dt = h / f64::from(MAX_STEPS);
    while left > 0.0 {
        let fast = w.length();
        let dt = if fast * left > MAX_TURN { kn_math::det::max(MAX_TURN / fast, min_dt) } else { left };
        let dt = if dt * 1.5 >= left { left } else { dt };
        let k1 = (w, angular_acceleration(r, ib, w, (tau, &levers)));
        let stage = |c: f64, prev: (DVec3, DVec3)| {
            let theta = prev.0 * (c * dt);
            let rs = (DQuat::from_scaled_axis(theta) * r).normalize();
            let ws = w + prev.1 * (c * dt);
            (dexp_inv(theta, ws), angular_acceleration(rs, ib, ws, (tau, &levers)))
        };
        let k2 = stage(0.5, k1);
        let k3 = stage(0.5, k2);
        let k4 = stage(1.0, k3);
        let turn = (k1.0 + (k2.0 + k3.0) * 2.0 + k4.0) * (dt / 6.0);
        r = (DQuat::from_scaled_axis(turn) * r).normalize();
        w += (k1.1 + (k2.1 + k3.1) * 2.0 + k4.1) * (dt / 6.0);
        left -= dt;
    }
    let (dx, v) = (v0 * h + a * (0.5 * h * h), v0 + a * h);
    if !(w.is_finite() && v.is_finite() && dx.is_finite()) {
        return None;
    }
    Some(FreeMotion {
        dx,
        dth: if still_spin { w * h } else { kn_math::rotation_vector(r * start.inverse()) },
        v,
        w,
        inv_inertia: world_inertia(start, DVec3::ONE / ib),
    })
}

/// `m`, a free motion of `body` over `h` ([`free_motion`]), with its spin held fixed in space through the substep
/// when the spin Euler's equations end it with, read at the start's inertia, holds more than `1 + gain` times the
/// rotational energy the held spin does: the applied moments' change alone then, `ω + h I⁻¹ τ`, and the turn at the
/// mean of the two spins. `None` when the read is within `gain`.
///
/// A solve's rows read a substep's spin with the inertia at its start (`m.inv_inertia`), but Euler's equations turn
/// a fast spin about a thin body's axis with the axis as the body tumbles: read at the start, that swung spin is a
/// tumble across the axis, where the inertia is hundreds of times larger, and holds energy the body does not have.
/// The held spin keeps `I ω` at the start's inertia, the angular momentum the rows conserve: the gyroscopic term
/// dropped for that substep, as games commonly drop it (Catto, "Numerical Methods", GDC 2015).
#[must_use]
pub fn spin_held(body: &Rigid, m: &FreeMotion, h: f64, gain: f64) -> Option<FreeMotion> {
    let tau =
        if body.levers == DMat3::ZERO { body.torque } else { body.torque + lever_moment(body.rotation, &body.levers) };
    let w = body.w + m.inv_inertia * tau * h;
    let read = |s: DVec3| {
        let b = body.rotation.inverse() * s;
        b.dot(b * body.inertia)
    };
    (read(m.w) > read(w) * (1.0 + gain)).then(|| FreeMotion { dth: (body.w + w) * (0.5 * h), w, ..*m })
}

impl Tree {
    /// Whether the tree is one rigid body whose response is its inverse inertia: a single free body, or a composite
    /// the packed solver steps whole ([`Tree::rigid`]). A composite the general solver steps is not: its riders' loads
    /// are held through its free motion and read back by its articulated quantities.
    pub fn is_lone(&self) -> bool {
        self.links.len() == 1
            && self.is_free()
            && self.links.first().is_some_and(|l| (l.riders.is_empty() || self.rigid) && l.is_plain())
    }

    /// Whether the tree is a single free link, a lone body or a composite of welded bodies (its riders): one rigid
    /// body, which the packed solver can take whole (`kn-constraint`, `lone`), its contacts' anchors brought from each
    /// rider's frame to the link's.
    pub fn is_packable(&self) -> bool {
        self.links.len() == 1 && self.is_free() && self.links.first().is_some_and(crate::Link::is_plain)
    }

    /// Whether this tree is a single link welded rigidly to a static body (zero degrees of freedom: immobile, treated
    /// as still by the packed solver while retaining weld-load readout on its link and riders).
    #[must_use]
    pub fn is_fixed_world(&self) -> bool {
        self.links.len() == 1
            && self.links.first().is_some_and(|l| {
                matches!(l.parent, crate::Parent::World(_))
                    && l.joint.is_some_and(|(_, d)| matches!(d.kind, crate::JointKind::Fixed))
            })
    }

    /// [`Tree::integrate_free`] for a lone body (see [`free_motion`]).
    pub fn integrate_lone(&mut self, g: DVec3, h: f64) -> bool {
        let Some(l) = self.links.first_mut() else { return false };
        let start = l.pose;
        let body = Rigid {
            rotation: start.rotation,
            mass: l.mass,
            inertia: l.inertia,
            force: l.force,
            torque: l.torque,
            levers: DMat3::ZERO,
            v: self.root_v,
            w: self.root_w,
        };
        let Some(m) = free_motion(&body, g, h) else { return false };
        self.root_rk.start = start;
        self.root_rk.dx = m.dx;
        self.root_rk.dth = m.dth;
        self.root_rk.v_free = m.v;
        self.root_rk.w_free = m.w;
        self.root_v = m.v;
        self.root_w = m.w;
        self.root_sv = Sv::new(m.w, m.v);
        self.root_ia_inv = Si { aa: m.inv_inertia, al: DMat3::ZERO, ll: DMat3::IDENTITY / l.mass };
        l.rk.start = Some(JointPos::None);
        l.v = self.root_sv;
        l.dyn_.at = start.position;
        l.dyn_.n = 0;
        l.dyn_.qdd = DVec3::ZERO;
        true
    }

    /// [`Tree::propagate`] for a lone body: `Δv = M⁻¹ p` for the summed spatial impulse `p`.
    pub fn propagate_lone(&mut self, sources: &[super::Source]) -> Sv {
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
