//! The articulated-body algorithm (Featherstone, *Rigid Body Dynamics Algorithms*, table 7.1), in absolute
//! coordinates about each link's centre of mass, with joint springs and dampers treated implicitly (backward Euler in joint
//! space, as a joint "armature": the spring's and damper's next-step force moved onto the left-hand side).

use kn_math::{DMat3, DVec3};

use super::kinematics::{parent_frame, parent_pose};
use super::{JointPos, Parent, Tree, world_inertia};
use crate::joint::{JointDesc, JointKind};
use kn_body::Pose;
use kn_body::{Si, Sv};

/// Component `k` (0, 1 or 2) of a vector.
pub fn comp(v: DVec3, k: usize) -> f64 {
    match k {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

/// A vector with component `k` set.
pub fn with_comp(mut v: DVec3, k: usize, x: f64) -> DVec3 {
    match k {
        0 => v.x = x,
        1 => v.y = x,
        _ => v.z = x,
    }
    v
}

/// Element (row, col) of a matrix.
pub fn el(m: &DMat3, row: usize, col: usize) -> f64 {
    comp(m.col(col), row)
}

/// `Uᵀ m` for a link's (up to three) columns.
pub fn ut(u: &[Sv; 3], m: Sv) -> DVec3 {
    DVec3::new(u[0].dot(m), u[1].dot(m), u[2].dot(m))
}

/// `Σ U_k x_k`.
pub fn u_mul(u: &[Sv; 3], x: DVec3) -> Sv {
    u[0] * x.x + u[1] * x.y + u[2] * x.z
}

/// A joint spring's and damper's explicit force for this substep and its implicit "armature" (`h c + h² k`).
fn compliance(desc: &JointDesc, q: JointPos, qd: DVec3, h: f64, parent_frame_rot: kn_math::DQuat) -> (DVec3, f64) {
    let c = desc.compliance;
    let (k, d) = match desc.kind {
        JointKind::Slider { .. } => (c.linear_stiffness.value(), c.linear_damping.value()),
        JointKind::Fixed => (0.0, 0.0),
        JointKind::Hinge { .. } | JointKind::Ball => (c.angular_stiffness.value(), c.angular_damping.value()),
    };
    let x = match q {
        JointPos::Angle(a) => DVec3::new(a, 0.0, 0.0),
        JointPos::Travel(t) => DVec3::new(t, 0.0, 0.0),
        JointPos::Rot(r) => parent_frame_rot * kn_math::rotation_vector(r),
        JointPos::None => DVec3::ZERO,
    };
    (-x * k - qd * (d + h * k), h * d + h * h * k)
}

/// A link's results from pass 1.
#[derive(Clone, Copy)]
struct Pass1 {
    v: Sv,
    at: DVec3,
    n: usize,
    s: [Sv; 3],
    c: Sv,
    ia: Si,
    pa: Sv,
    tau: DVec3,
    armature: f64,
}

/// A link's results from pass 2: its accumulated quantities, its joint's terms, and what it passes to its parent.
#[derive(Clone, Copy)]
struct Pass2 {
    ia: Si,
    pa: Sv,
    u: [Sv; 3],
    dinv: DMat3,
    uu: DVec3,
    out_ia: Si,
    out_pa: Sv,
}

/// A link's results from pass 3.
#[derive(Clone, Copy)]
struct Pass3 {
    a: Sv,
    qdd: DVec3,
}

impl Tree {
    /// Runs the three passes for one substep with gravity `g` and step `h`, storing every link's articulated
    /// quantities and accelerations. Returns `false` if the tree's inertia was singular (it is then left still).
    /// A large tree runs them branch by branch on the thread pool (`branches.rs`), with the same results.
    pub fn articulated_body(&mut self, statics: &[Pose], g: DVec3, h: f64) -> bool {
        self.root_sv = Sv::new(self.root_w, self.root_v);
        self.branches.update(&self.links);
        self.outward_velocities(statics, g, h);
        self.inward_inertias();
        self.outward_accelerations()
    }

    /// Where each link's held forces are in `held`: the run its cursor passes at that link (the forces are sorted
    /// by link), as `(start, end)`.
    fn held_runs(&self) -> Vec<(usize, usize)> {
        let mut runs = Vec::with_capacity(self.links.len());
        let mut k = 0;
        for i in 0..self.links.len() {
            let start = k;
            while self.held.get(k).is_some_and(|h| h.link <= i) {
                k += 1;
            }
            runs.push((start, k));
        }
        runs
    }

    /// Pass 1 for link `i`, given its parent's velocity and reference point (a link parent's, from this pass).
    fn velocity_one(
        &self,
        i: usize,
        statics: &[Pose],
        (g, h): (DVec3, f64),
        parent: Option<(Sv, DVec3)>,
        held: (usize, usize),
    ) -> Option<Pass1> {
        let (s, n) = self.motion_subspace(i, statics);
        let link = self.links.get(i)?;
        let v_parent = match link.parent {
            Parent::Free => self.root_sv,
            Parent::World(_) => Sv::ZERO,
            Parent::Link(_) => parent.map_or(Sv::ZERO, |(v, at)| v.shift_motion(link.pose.position - at)),
        };
        let (tau, armature) = match link.joint {
            Some((_, desc)) => {
                let pf = parent_pose(&self.links, statics, link.parent)
                    .map_or(kn_math::DQuat::IDENTITY, |b| b.compose(&parent_frame(&desc)).rotation);
                let (tau, armature) = compliance(&desc, link.q, link.qd, h, pf);
                // A drive's damping, like a damper's, is moved onto the left-hand side: one-axis joints only.
                let c = if desc.dofs() == 1 { link.dyn_.drive_damping } else { 0.0 };
                // The geometric stiffness's armature, constant (`stiff.rs`), in any stepped pass.
                let geometric = if h > 0.0 { link.dyn_.geometric } else { 0.0 };
                (tau - DVec3::new(c * link.qd.x, 0.0, 0.0), armature + h * c + geometric)
            }
            None => (DVec3::ZERO, 0.0),
        };
        let joint_v = u_mul(&s, link.qd);
        let v = if link.parent == Parent::Free { v_parent } else { v_parent + joint_v };
        let c = match link.joint.map(|(_, d)| d.kind) {
            // A ball's subspace has world-fixed axes and moves only with its anchor: Ṡ q̇ = (0, ṗ × q̇), with ṗ
            // the anchor's velocity as a point of the parent. Axes fixed in the bodies give Ṡ q̇ = v × S q̇
            // (RBDA eq. 3.39).
            Some(JointKind::Ball) => {
                let anchor = ball_anchor(&s);
                Sv::new(DVec3::ZERO, v_parent.point_velocity(anchor).cross(link.qd))
            }
            _ => v.cross_motion(joint_v),
        };
        let at = link.pose.position;
        let inertia = Si::rigid(link.mass, DVec3::ZERO, world_inertia(link.pose.rotation, link.inertia));
        let mut f_ext = Sv::new(link.torque, g * link.mass + link.force);
        let mut held_tau = DVec3::ZERO;
        for k in self.held.get(held.0..held.1).unwrap_or(&[]).iter().filter(|k| k.link == i) {
            f_ext += Sv::new((link.pose.rotation * k.local).cross(k.force) + k.moment, k.force);
            held_tau += k.tau;
        }
        let pa = v.cross_force(inertia.mul_motion(v)) - f_ext;
        let tau = tau + held_tau + DVec3::new(link.dyn_.drive, 0.0, 0.0);
        Some(Pass1 { v, at, n, s, c, ia: inertia, pa, tau, armature })
    }

    /// Stores pass 1's results at link `i`.
    fn put_velocity(&mut self, i: usize, r: Pass1) {
        let Some(l) = self.links.get_mut(i) else { return };
        l.v = r.v;
        let dy = &mut l.dyn_;
        dy.at = r.at;
        dy.n = r.n;
        dy.s = r.s;
        dy.c = r.c;
        dy.ia = r.ia;
        dy.pa = r.pa;
        dy.pa1 = r.pa;
        dy.tau = r.tau;
        dy.armature = r.armature;
    }

    /// Pass 1: velocities, velocity-product accelerations, rigid inertias and bias forces.
    fn outward_velocities(&mut self, statics: &[Pose], g: DVec3, h: f64) {
        let runs = self.held_runs();
        let run = |i: usize| runs.get(i).copied().unwrap_or((0, 0));
        if self.branches.parallel() {
            let out = self.branches.outward(&self.links, |i, parent: Option<Pass1>| {
                self.velocity_one(i, statics, (g, h), parent.map(|p| (p.v, p.at)), run(i))
            });
            for (i, r) in out.into_iter().enumerate() {
                if let Some(r) = r {
                    self.put_velocity(i, r);
                }
            }
            return;
        }
        for i in 0..self.links.len() {
            let parent = match self.links.get(i).map(|l| l.parent) {
                Some(Parent::Link(p)) => self.links.get(p).map(|l| (l.v, l.dyn_.at)),
                _ => None,
            };
            if let Some(r) = self.velocity_one(i, statics, (g, h), parent, run(i)) {
                self.put_velocity(i, r);
            }
        }
    }

    /// Pass 2 for a link whose articulated inertia and bias force `(ia, pa)` hold its children's: its joint's terms,
    /// and the inertia and bias force it passes on, about its own reference point.
    fn project_one(dy: &crate::LinkDynamics, ia_now: Si, pa_now: Sv) -> ([Sv; 3], DMat3, DVec3, Si, Sv) {
        let mut u = dy.u;
        for (u, s) in u.iter_mut().zip(&dy.s) {
            *u = ia_now.mul_motion(*s);
        }
        let mut d = DMat3::IDENTITY;
        for (row, s) in dy.s.iter().enumerate().take(dy.n) {
            for (col, uc) in u.iter().enumerate().take(dy.n) {
                let arm = if row == col { dy.armature } else { 0.0 };
                d = set_el(d, row, col, s.dot(*uc) + arm);
            }
        }
        let ball = dy.n == 3;
        let anchor = ball_anchor(&dy.s);
        let about_anchor = ia_now.shift(-anchor);
        // A ball's armature: its own, plus the floor that bounds its inertia's conditioning (`BALL_CONDITION`).
        let aa = about_anchor.aa;
        let armature = if ball {
            dy.armature + BALL_CONDITION * (aa.x_axis.x + aa.y_axis.y + aa.z_axis.z) / 3.0
        } else {
            dy.armature
        };
        if ball {
            // The same D, from the inertia about the anchor (where S = (I, 0)): better conditioned.
            d = aa + DMat3::IDENTITY * armature;
        }
        let dinv = kn_body::spatial::inverse(d).unwrap_or(DMat3::ZERO);
        let uu = dy.tau - ut(&dy.s, pa_now);
        let ia = if ball {
            ball_projected(&about_anchor, &dinv, armature).shift(anchor)
        } else {
            let mut ia = ia_now;
            for (row, ur) in u.iter().enumerate().take(dy.n) {
                for (col, uc) in u.iter().enumerate().take(dy.n) {
                    ia = ia.sub_outer(*ur, *uc, el(&dinv, row, col));
                }
            }
            ia
        };
        let pa = pa_now + ia.mul_motion(dy.c) + u_mul(&u, dinv * uu);
        (u, dinv, uu, ia, pa)
    }

    /// Pass 2: articulated inertias and bias forces, leaves to root.
    fn inward_inertias(&mut self) {
        if self.branches.parallel() {
            let links = &self.links;
            let out = self.branches.inward(links, |i, children: &mut dyn Iterator<Item = Pass2>| {
                let link = links.get(i)?;
                let (mut ia, mut pa) = (link.dyn_.ia, link.dyn_.pa);
                for c in children {
                    ia += c.out_ia;
                    pa += c.out_pa;
                }
                let (u, dinv, uu, ia_out, pa_out) = Self::project_one(&link.dyn_, ia, pa);
                let d = match link.parent {
                    Parent::Link(p) => links.get(p).map(|pl| link.dyn_.at - pl.dyn_.at),
                    _ => None,
                };
                let (out_ia, out_pa) = d.map_or((ia_out, pa_out), |d| (ia_out.shift(d), pa_out.shift_force(d)));
                Some(Pass2 { ia, pa, u, dinv, uu, out_ia, out_pa })
            });
            for (l, r) in self.links.iter_mut().zip(out) {
                if let Some(r) = r {
                    let dy = &mut l.dyn_;
                    (dy.ia, dy.pa, dy.u, dy.dinv, dy.uu) = (r.ia, r.pa, r.u, r.dinv, r.uu);
                }
            }
            return;
        }
        for i in (0..self.links.len()).rev() {
            let Some(link) = self.links.get_mut(i) else { continue };
            let (parent, at) = (link.parent, link.dyn_.at);
            let dy = &mut link.dyn_;
            let (u, dinv, uu, ia, pa) = Self::project_one(dy, dy.ia, dy.pa);
            (dy.u, dy.dinv, dy.uu) = (u, dinv, uu);
            if let Parent::Link(p) = parent
                && let Some(pl) = self.links.get_mut(p)
            {
                let d = at - pl.dyn_.at;
                pl.dyn_.ia += ia.shift(d);
                pl.dyn_.pa += pa.shift_force(d);
            }
        }
    }

    /// Pass 3 for link `i`, given its parent's acceleration (a link parent's, from this pass).
    fn acceleration_one(&self, i: usize, a_root: Sv, parent: Option<Sv>) -> Option<Pass3> {
        let link = self.links.get(i)?;
        let dy = &link.dyn_;
        let a_parent = match link.parent {
            Parent::Free => return Some(Pass3 { a: a_root, qdd: DVec3::ZERO }),
            Parent::World(_) => Sv::ZERO,
            Parent::Link(p) => match (parent, self.links.get(p)) {
                (Some(a), Some(pl)) => a.shift_motion(dy.at - pl.dyn_.at),
                _ => Sv::ZERO,
            },
        };
        let a1 = a_parent + dy.c;
        let qdd = dy.dinv * (dy.uu - ut(&dy.u, a1));
        Some(Pass3 { a: a1 + u_mul(&dy.s, qdd), qdd })
    }

    /// Pass 3: accelerations, root to leaves. `false` if a free root's inertia is singular.
    fn outward_accelerations(&mut self) -> bool {
        let mut ok = true;
        let mut a_root = Sv::ZERO;
        if let Some(root) = self.links.first()
            && root.parent == Parent::Free
        {
            match invert_spatial(&root.dyn_.ia) {
                Some(inv) => {
                    self.root_ia_inv = inv;
                    a_root = -inv.mul_motion(root.dyn_.pa);
                }
                None => ok = false,
            }
        }
        let put = |l: &mut crate::Link, r: Pass3| {
            l.dyn_.a = r.a;
            l.dyn_.qdd = r.qdd;
        };
        if self.branches.parallel() {
            let out = self
                .branches
                .outward(&self.links, |i, parent: Option<Pass3>| self.acceleration_one(i, a_root, parent.map(|p| p.a)));
            for (l, r) in self.links.iter_mut().zip(out) {
                if let Some(r) = r {
                    put(l, r);
                }
            }
            return ok;
        }
        for i in 0..self.links.len() {
            let parent = match self.links.get(i).map(|l| l.parent) {
                Some(Parent::Link(p)) => self.links.get(p).map(|l| l.dyn_.a),
                _ => None,
            };
            let r = self.acceleration_one(i, a_root, parent);
            if let (Some(r), Some(l)) = (r, self.links.get_mut(i)) {
                put(l, r);
            }
        }
        ok
    }

    /// Link spatial velocities from the root's and the joints' velocities.
    pub fn refresh_velocities(&mut self) {
        for i in 0..self.links.len() {
            let Some(link) = self.links.get(i) else { continue };
            let v = match link.parent {
                Parent::Free => self.root_sv,
                Parent::World(_) => u_mul(&link.dyn_.s, link.qd),
                Parent::Link(p) => {
                    self.links.get(p).map_or(Sv::ZERO, |l| l.v.shift_motion(link.dyn_.at - l.dyn_.at))
                        + u_mul(&link.dyn_.s, link.qd)
                }
            };
            if let Some(l) = self.links.get_mut(i) {
                l.v = v;
            }
        }
    }
}

/// A ball joint's anchor relative to the link's reference point, from its subspace columns `(eₖ, p × eₖ)`: `p × eₓ = (0, p_z, -p_y)`
/// and `p × e_y = (-p_z, 0, p_x)`.
fn ball_anchor(s: &[Sv; 3]) -> DVec3 {
    DVec3::new(s[1].lin.z, -s[0].lin.z, s[0].lin.y)
}

/// The articulated inertia a ball joint passes to its parent, `Iᴬ − U D⁻¹ Uᵀ`, in closed form about the anchor
/// `[[A, B], [Bᵀ, C]]`, where `U = (A, Bᵀ)` and `D = A + k I` (`k` the armature). Since `I − A D⁻¹ = k D⁻¹`:
/// `[[k A D⁻¹, k D⁻¹ B], [·, C − Bᵀ D⁻¹ B]]`. Without a spring it is exactly translational, a ball passing no moment.
/// Subtracting `U D⁻¹ Uᵀ` numerically instead amplifies rounding by the ratio of the link's bending to twisting
/// inertia at every joint, about fourfold per link of a steel chain, and a 50-link chain's inertia went indefinite.
fn ball_projected(about_anchor: &Si, dinv: &DMat3, armature: f64) -> Si {
    let (a, b, c) = (about_anchor.aa, about_anchor.al, about_anchor.ll);
    let ll = c - b.transpose() * *dinv * b;
    let sym = |m: DMat3| (m + m.transpose()) * 0.5;
    if armature == 0.0 {
        return Si { aa: DMat3::ZERO, al: DMat3::ZERO, ll: sym(ll) };
    }
    Si { aa: sym(a * *dinv * armature), al: *dinv * b * armature, ll: sym(ll) }
}

/// The least armature a ball joint carries, as a fraction of its subtree's mean inertia about its anchor. A thin
/// link holding a heavy load on a ball at its end turns about its own axis on its own inertia alone: a 1 g link
/// under 100 t has 4.5e-7 kg·m² about its axis against 7e3 across it, and rounding in the load's terms spun it up
/// until its motion was no longer finite (core stress gate, the fuzzer; `kn-physics` test
/// `a_light_chain_holds_a_heavy_load`, still open: see its issue). A floor of 1e-8 bounds the condition to 1e8, eight orders above double
/// precision's rounding; it adds inertia only to such a spin, which carries no load (a joint's armature,
/// Featherstone, *Rigid Body Dynamics Algorithms*, 2008, section 9.6).
const BALL_CONDITION: f64 = 1e-8;

/// A matrix with element (row, col) set.
fn set_el(m: DMat3, row: usize, col: usize, x: f64) -> DMat3 {
    let mut cols = [m.x_axis, m.y_axis, m.z_axis];
    if let Some(c) = cols.get_mut(col) {
        *c = with_comp(*c, row, x);
    }
    DMat3::from_cols(cols[0], cols[1], cols[2])
}

/// The inverse of a symmetric spatial inertia, by blocks (Schur complement on the linear block).
pub fn invert_spatial(m: &Si) -> Option<Si> {
    let c_inv = kn_body::spatial::inverse(m.ll)?;
    let bt = m.al.transpose();
    let s_inv = kn_body::spatial::inverse(m.aa - m.al * c_inv * bt)?;
    let x = -(s_inv * m.al * c_inv);
    let ll = c_inv + c_inv * bt * s_inv * m.al * c_inv;
    Some(Si { aa: s_inv, al: x, ll })
}
