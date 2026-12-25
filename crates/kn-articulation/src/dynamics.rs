//! The articulated-body algorithm (Featherstone, *Rigid Body Dynamics Algorithms*, table 7.1), in absolute
//! coordinates about each link's centre of mass, with joint dampers treated implicitly (backward Euler in joint space,
//! as a joint "armature": the damper's next-step force moved onto the left-hand side) and joint springs given an
//! armature that keeps the Runge-Kutta steps stable without damping them (`compliance`).

pub use invert::invert_spatial;
use kn_math::{DMat3, DVec3};

use super::kinematics::{joint_transform, parent_frame, parent_pose};
use super::{JointPos, Parent, Tree};
use crate::joint::{JointDesc, JointKind};
use kn_body::Pose;
use kn_body::spatial::{crossed, crossing};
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

/// `Uᵀ m` for a link's (up to three) columns.
pub fn ut(u: &[Sv; 3], m: Sv) -> DVec3 {
    DVec3::new(u[0].dot(m), u[1].dot(m), u[2].dot(m))
}

/// `Σ U_k x_k`.
pub fn u_mul(u: &[Sv; 3], x: DVec3) -> Sv {
    u[0] * x.x + u[1] * x.y + u[2] * x.z
}

/// The share of `h² k` a joint spring adds to its joint's inertia: Newmark's average-acceleration effective mass
/// `M + β h² K` with `β = ¼` (Newmark, "A method of computation for structural dynamics", J. Eng. Mech. Div. ASCE
/// 85(3), 1959; Hughes, *The Finite Element Method*, 1987, §9.1).
const SPRING_ARMATURE: f64 = 0.25;

/// A joint spring's and damper's explicit force and their implicit "armature". The damper is backward Euler: force
/// `−c q̇`, armature `h c`. The spring's force is `−k x` alone, with the armature `¼ H² k` sized to the substep `H`
/// (`spring`), the same for every Runge-Kutta step in it: an inertia added in proportion to the stiffness, as selective
/// mass scaling adds it to raise an explicit method's stable step (Olovsson, Simonsson and Unosson, "Selective mass
/// scaling for explicit finite element analyses", IJNME 63(10), 2005). The joint then rings at
/// `ω' = ω / √(1 + ¼ (H ω)²)`, so a Runge-Kutta step `h ≤ H` has `h ω' < 2`, inside classical Runge-Kutta's stable
/// interval `2√2` on the imaginary axis (Hairer and Wanner, *Solving Ordinary Differential Equations II*, section
/// IV.2) for any stiffness, and the motion keeps `½ (I + ¼ H² k) q̇² + ½ k q²` to Runge-Kutta's accuracy. Backward
/// Euler's `−h k q̇` (with armature `h² k`) was a damper of ratio `h ω / 2` that is not in the model, and an armature
/// sized to each Runge-Kutta step changed that kept energy as the steps were split and joined (#71).
fn compliance(
    desc: &JointDesc,
    q: JointPos,
    qd: DVec3,
    (h, spring): (f64, f64),
    parent_frame_rot: kn_math::DQuat,
) -> (DVec3, f64) {
    let (k, d) = spring_and_damper(desc);
    // Most joints have neither, and a ball's turn from rest is dear to read.
    if k == 0.0 && d == 0.0 {
        return (DVec3::ZERO, 0.0);
    }
    let x = match q {
        JointPos::Angle(a) => DVec3::new(a, 0.0, 0.0),
        JointPos::Travel(t) => DVec3::new(t, 0.0, 0.0),
        JointPos::Rot(r) => parent_frame_rot * kn_math::rotation_vector(r),
        JointPos::None | JointPos::Bushing { .. } => DVec3::ZERO,
    };
    (-x * k - qd * d, h * d + spring_armature(desc, spring))
}

/// A joint's spring stiffness and damping on its own coordinates: a slider's linear pair, a hinge's or a ball's
/// angular one; none on a fixed joint, and none here on a bushing, whose springs are its own (`slide.rs`, `forces`).
pub(crate) fn spring_and_damper(desc: &JointDesc) -> (f64, f64) {
    let c = desc.compliance;
    match desc.kind {
        JointKind::Slider { .. } => (c.linear_stiffness.value(), c.linear_damping.value()),
        JointKind::Fixed | JointKind::Bushing(_) | JointKind::Pin { .. } | JointKind::Socket { .. } => (0.0, 0.0),
        JointKind::Hinge { .. } | JointKind::Ball => (c.angular_stiffness.value(), c.angular_damping.value()),
    }
}

/// The armature a joint's spring adds to its joint's inertia for the substep `spring`, `¼ H² k` ([`compliance`]).
pub(crate) fn spring_armature(desc: &JointDesc, spring: f64) -> f64 {
    SPRING_ARMATURE * spring * spring * spring_and_damper(desc).0
}

impl Tree {
    /// Runs the three passes for one substep with gravity `g` and step `h`, storing every link's articulated
    /// quantities and accelerations. Returns `false` if the tree's inertia was singular (it is then left still).
    pub fn articulated_body(&mut self, statics: &[Pose], g: DVec3, h: f64) -> bool {
        self.articulated_body_with(statics, g, (h, h), Some(BALL_CONDITION))
    }

    /// [`Tree::articulated_body`], each ball's conditioning floor `condition` of its subtree's mean inertia (zero: its
    /// own armature alone, for a solve refined to convergence, `momentum.rs`; `None`: the floors it last had, `lean.rs`).
    /// `steps` is the step `h` and the substep its springs' armature is sized to (`compliance`).
    pub(crate) fn articulated_body_with(
        &mut self,
        statics: &[Pose],
        g: DVec3,
        steps: (f64, f64),
        condition: Option<f64>,
    ) -> bool {
        self.flat.left(false);
        self.root_sv = Sv::new(self.root_w, self.root_v);
        self.outward_velocities(statics, g, steps);
        self.inward_inertias(condition);
        self.outward_accelerations()
    }

    /// Pass 1: velocities, velocity-product accelerations, rigid inertias and bias forces.
    fn outward_velocities(&mut self, statics: &[Pose], g: DVec3, steps: (f64, f64)) {
        // The held forces are sorted by link: a cursor walks them with the links.
        let mut held = 0;
        for i in 0..self.links.len() {
            let Some(link) = self.links.get(i) else { continue };
            // The parent's side of its joint, whose axes a drive reads, and the joint's own frame from it.
            let base = link.joint.as_ref().and_then(|(_, desc)| {
                parent_pose(&self.links, statics, link.parent).map(|b| (desc.kind, b.compose(&parent_frame(desc))))
            });
            let (s, n) = base.map_or(([Sv::ZERO; 3], 0), |(kind, base)| {
                crate::kinematics::subspace(kind, base.compose(&joint_transform(link.q)), link.pose.position)
            });
            let pf = base.map_or(kn_math::DQuat::IDENTITY, |(_, base)| base.rotation);
            let v_parent = match link.parent {
                Parent::Free => self.root_sv,
                Parent::World(_) => Sv::ZERO,
                Parent::Link(p) => {
                    self.links.get(p).map_or(Sv::ZERO, |l| l.v.shift_motion(link.pose.position - l.dyn_.at))
                }
            };
            // The held forces are sorted by link: this link's are the run at the cursor.
            while self.held.get(held).is_some_and(|k| k.link < i) {
                held += 1;
            }
            let start = held;
            while self.held.get(held).is_some_and(|k| k.link == i) {
                held += 1;
            }
            let Some(l) = self.links.get_mut(i) else { continue };
            velocity(l, (s, n), v_parent, pf, self.held.get(start..held).unwrap_or_default(), g, steps);
        }
    }

    /// Pass 2: articulated inertias and bias forces, leaves to root.
    fn inward_inertias(&mut self, condition: Option<f64>) {
        for i in (0..self.links.len()).rev() {
            let Some(link) = self.links.get_mut(i) else { continue };
            let (parent, at) = (link.parent, link.dyn_.at);
            let (ia, pa) = reduce(link, condition);
            if let Parent::Link(p) = parent
                && let Some(pl) = self.links.get_mut(p)
            {
                let d = at - pl.dyn_.at;
                pl.dyn_.ia += ia.shift(d);
                pl.dyn_.pa += pa.shift_force(d);
            }
        }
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
        for i in 0..self.links.len() {
            let Some(link) = self.links.get(i) else { continue };
            let a_parent = match link.parent {
                Parent::Free => a_root,
                Parent::World(_) => Sv::ZERO,
                Parent::Link(p) => {
                    self.links.get(p).map_or(Sv::ZERO, |l| l.dyn_.a.shift_motion(link.dyn_.at - l.dyn_.at))
                }
            };
            let Some(l) = self.links.get_mut(i) else { continue };
            // A bushing's slide first, then its ball from the frame between them (`slide.rs`).
            let a_parent = match l.slide.as_deref_mut() {
                Some(slide) => slide.accelerate(a_parent),
                None => a_parent,
            };
            let dy = &mut l.dyn_;
            if l.parent == Parent::Free {
                dy.a = a_root;
                dy.qdd = DVec3::ZERO;
                continue;
            }
            let a1 = a_parent + dy.c;
            dy.qdd = dy.d_solve(dy.uu - dy.u_onto(a1));
            dy.a = a1 + dy.s_mul(dy.qdd);
        }
        ok
    }

    /// Link spatial velocities from the root's and the joints' velocities.
    pub fn refresh_velocities(&mut self) {
        for i in 0..self.links.len() {
            let Some(link) = self.links.get(i) else { continue };
            let v = match (link.parent, &link.slide) {
                (Parent::Free, _) => self.root_sv,
                (Parent::World(_), None) => u_mul(&link.dyn_.s, link.qd),
                (Parent::World(_), Some(slide)) => Sv::new(DVec3::ZERO, slide.rate) + u_mul(&link.dyn_.s, link.qd),
                (Parent::Link(p), slide) => {
                    let base = self.links.get(p).map_or(Sv::ZERO, |l| l.v.shift_motion(link.dyn_.at - l.dyn_.at));
                    let base = slide.as_ref().map_or(base, |s| base + Sv::new(DVec3::ZERO, s.rate));
                    base + u_mul(&link.dyn_.s, link.qd)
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
/// Given about the link's reference point, the anchor `anchor` from it.
fn ball_projected(about_anchor: &Si, dinv: &DMat3, armature: f64, anchor: DVec3) -> Si {
    let (a, b, c) = (about_anchor.aa, about_anchor.al, about_anchor.ll);
    let ll = c - b.transpose() * *dinv * b;
    let sym = |m: DMat3| (m + m.transpose()) * 0.5;
    if armature == 0.0 {
        // Its shift has the linear block's terms alone.
        let ll = sym(ll);
        let dc = crossing(anchor, &ll);
        return Si { aa: DMat3::ZERO - crossed(&dc, anchor), al: dc, ll };
    }
    Si { aa: sym(a * *dinv * armature), al: *dinv * b * armature, ll: sym(ll) }.shift(anchor)
}

/// [`ball_projected`] for an armature that differs by axis, a matrix `K` in world axes (a bushing's: `slide.rs`):
/// since `I − A D⁻¹ = K D⁻¹` with `D = A + K`, `[[K D⁻¹ A, K D⁻¹ B], [·, C − Bᵀ D⁻¹ B]]`.
fn ball_projected_by(about_anchor: &Si, dinv: &DMat3, armature: DMat3) -> Si {
    let (a, b, c) = (about_anchor.aa, about_anchor.al, about_anchor.ll);
    let sym = |m: DMat3| (m + m.transpose()) * 0.5;
    let kd = armature * *dinv;
    Si { aa: sym(kd * a), al: kd * b, ll: sym(c - b.transpose() * *dinv * b) }
}

/// The least inertia a ball-jointed link carries about its anchor beyond its articulated inertia, as a fraction of
/// that inertia's mean (added to the link, not to the joint's rate: `inward_inertias`). A thin
/// link holding a heavy load on a ball at its end turns about its own axis on its own inertia alone: a 1 g link
/// under 100 t has 4.5e-7 kg·m² about its axis against 7e3 across it, and rounding in the load's terms spun it up
/// until its motion was no longer finite (core stress gate, the fuzzer; `kn-physics` test
/// `a_light_chain_holds_a_heavy_load`, still open: see its issue). A floor of 1e-8 bounds the condition to 1e8, eight
/// orders above double precision's rounding; it adds inertia only to the link's own turning about its anchor, which a
/// ball carries no moment about, so no load (as a rotor's armature adds to a joint's, Featherstone, *Rigid Body
/// Dynamics Algorithms*, 2008, section 9.6, but in the world's frame, not the joint's).
pub(crate) const BALL_CONDITION: f64 = 1e-8;

/// Pass 1 for one link (Featherstone, *Rigid Body Dynamics Algorithms*, 2008, table 7.1): its velocity from its
/// parent's `v_parent` (at its centre) and its joint rate, the velocity-product acceleration, its rigid inertia and
/// bias force with gravity `g`, its own forces and the forces `held` on it, and its joint's forces (`pf` the parent
/// joint frame's rotation). Shared by the serial pass and the branch-by-branch step (`dynamics/branches.rs`), which
/// must do the very same arithmetic.
fn velocity(
    link: &mut crate::Link,
    (s, n): ([Sv; 3], usize),
    v_parent: Sv,
    pf: kn_math::DQuat,
    held: &[crate::Held],
    g: DVec3,
    (h, spring): (f64, f64),
) {
    let (tau, armature) = match &link.joint {
        Some((_, desc)) => {
            // The joint's own damper, as a drive's below, reads the Runge-Kutta step's start rate: read at each stage's
            // own rate, with its armature `h c`, the stages' growth was taken a second time, and the damper weighed
            // as `m + 3/2 h c` against the `m + h c` the solve's impulses meet. A 25 kg block on a 21 kN/m, 1.7 kN·s/m
            // slider standing on a spring row then rested 9 % high, moving at 0.5 mm/s in a still position
            // (`kn-physics` test `a_spring_row_on_a_damped_sprung_slider_settles_under_its_weight`).
            let damped = if h > 0.0 { link.rk.qd0 } else { link.qd };
            let (tau, armature) = compliance(desc, link.q, damped, (h, spring), pf);
            // A drive's damping, like a damper's, is moved onto the left-hand side: one-axis joints only.
            let c = if desc.dofs() == 1 { link.dyn_.drive_damping } else { 0.0 };
            // The geometric stiffness's armature, constant (`stiff.rs`), wherever the springs' is counted: in the free motion and in what moves its
            // rates on from there (`momentum.rs`).
            let geometric = if spring > 0.0 { link.dyn_.geometric } else { 0.0 };
            // The damper is backward Euler: `F − c (q̇₀ + h q̈)`, the step's start rate `q̇₀` read at every
            // Runge-Kutta stage, `c h q̈` taken implicitly by the armature `h c`. Read at each stage's own rate, the
            // stages' growth, `½ h q̈` on average, was taken a second time: a slider held on a wall by a 2 kN line at
            // 200 kN·s/m was given 1.29 kN, and a held cylinder's oil read more than its arm was given (the soil
            // spike: 3.6 kN on an excavator's arm). A pass that steps nothing (`h` zero) reads the rate as it stands.
            let rate = if h > 0.0 { link.rk.qd0.x } else { link.qd.x };
            (tau - DVec3::new(c * rate, 0.0, 0.0), armature + h * c + geometric)
        }
        None => (DVec3::ZERO, 0.0),
    };
    let (tau, armature) = bushing(link, (tau, armature), pf, (h, spring));
    // A bushing's ball hangs from the frame its slide carries (`slide.rs`).
    let v_parent = match &link.slide {
        Some(slide) => v_parent + Sv::new(DVec3::ZERO, slide.rate),
        None => v_parent,
    };
    let joint_v = columns::along(&s, n, link.qd);
    let v = if link.parent == Parent::Free { v_parent } else { v_parent + joint_v };
    let c = match link.joint.as_ref().map(|(_, d)| d.kind) {
        // A ball's subspace has world-fixed axes and moves only with its anchor: Ṡ q̇ = (0, ṗ × q̇), with ṗ
        // the anchor's velocity as a point of the parent. Axes fixed in the bodies give Ṡ q̇ = v × S q̇
        // (RBDA eq. 3.39).
        Some(JointKind::Ball | JointKind::Bushing(_)) => {
            let anchor = ball_anchor(&s);
            Sv::new(DVec3::ZERO, v_parent.point_velocity(anchor).cross(link.qd))
        }
        _ => v.cross_motion(joint_v),
    };
    let at = link.pose.position;
    let plain = link.added.is_zero();
    let inertia = link.inertia_in(link.pose.rotation, plain);
    let mut f_ext = Sv::new(link.torque, g * link.mass + link.force);
    let mut held_tau = DVec3::ZERO;
    for k in held {
        f_ext += Sv::new((link.pose.rotation * k.local).cross(k.force) + k.moment, k.force);
        held_tau += k.tau;
    }
    // A body with no added inertia has its momentum by its own two blocks, the others nought.
    let momentum = if plain {
        Sv::new(inertia.aa * v.ang + DVec3::ZERO, v.lin * link.mass + DVec3::ZERO)
    } else {
        inertia.mul_motion(v)
    };
    let mut pa = v.cross_force(momentum) - f_ext;
    // Added only when there is damping, so an undamped link's arithmetic is as it was to the bit.
    let damped = (!link.damping.is_zero()).then(|| damping(link, v, h));
    if let Some((_, bias)) = damped {
        pa += bias;
    }
    link.v = v;
    let dy = &mut link.dyn_;
    dy.at = at;
    dy.n = n;
    dy.s = s;
    dy.c = c;
    dy.ia = damped.map_or(inertia, |(implicit, _)| inertia + implicit);
    dy.pa = pa;
    dy.pa1 = pa;
    dy.vb = v;
    dy.tau = tau + held_tau + DVec3::new(dy.drive, 0.0, 0.0);
    dy.armature = armature;
}

/// A link's damping (`Link::damping`, `C` in world axes about its centre) as its share of the articulated inertia,
/// `h C`, and of the bias force, `C v₀`: backward Euler, the wrench `−C (v₀ + h a)` with `v₀` its velocity at the
/// Runge-Kutta step's start, read at every stage, and `h C a` taken implicitly (Hairer and Wanner, *Solving Ordinary
/// Differential Equations II*, 2nd ed., 1996, section IV.3; as a joint damper is, `velocity`). Each stage's equation
/// is then the same, so for a constant inertia and force the step is exactly `(M + h C) v₁ = M v₀ + h F`. Only the
/// inertia takes it: the gyroscopic
/// bias stays `v ×* (I v)`. A pass that steps nothing (`h` zero) reads the wrench at the velocity as it stands.
fn damping(link: &mut crate::Link, v: Sv, h: f64) -> (Si, Sv) {
    let c = link.damping.rotated(kn_math::DMat3::from_quat(link.pose.rotation));
    if h > 0.0 {
        let v0 = *link.rk.v_damp.get_or_insert(v);
        (c.scaled(h), c.mul_motion(v0))
    } else {
        (Si::ZERO, c.mul_motion(v))
    }
}

/// Pass 2 for one link: its joint's `D⁻¹` and `u`, and the articulated inertia and bias force it passes to its
/// parent (Featherstone 2008, table 7.1), a ball's with its conditioning floor `condition`, or the floor it last had. Shared as [`velocity`]
/// is. Only a ball reads the link's inertia about its anchor: a hinge or a slider shifting it too spent a third of a
/// free-motion step's spatial shifts for nothing (the `freemotion` spike).
fn reduce(link: &mut crate::Link, condition: Option<f64>) -> (Si, Sv) {
    let dy = &mut link.dyn_;
    dy.uu = dy.tau - dy.s_onto(dy.pa);
    let ia = if dy.n == 3 {
        reduce_ball(dy, link.slide.as_deref().map(|s| s.turn_armature), condition)
    } else {
        reduce_axis(dy, 0.0)
    };
    let pa = dy.pa + ia.mul_motion(dy.c) + dy.u_mul(dy.d_solve(dy.uu));
    match link.slide.as_deref_mut() {
        Some(slide) => slide.reduce(ia, pa),
        None => (ia, pa),
    }
}

/// The inertia part of [`reduce`] for a link without a slide whose articulated inertia stands in `dy.ia`, with `spring` on its
/// joint's coordinates beside its armature: its `U` and `D⁻¹`, and the inertia it passes to its parent (`sprung.rs`).
pub(crate) fn reduce_inertia(dy: &mut crate::LinkDynamics, spring: DMat3) -> Si {
    if dy.n == 3 {
        reduce_ball(dy, (spring != DMat3::ZERO).then_some(spring), None)
    } else {
        reduce_axis(dy, spring.x_axis.x)
    }
}

/// `U`, `D⁻¹` and `Iᴬ − U D⁻¹ Uᵀ` for a joint of one axis with `spring` on it, or for none.
fn reduce_axis(dy: &mut crate::LinkDynamics, spring: f64) -> Si {
    dy.u = [Sv::ZERO; 3];
    if dy.n != 1 {
        dy.dinv = if dy.locked { DMat3::ZERO } else { DMat3::IDENTITY };
        return dy.ia;
    }
    let u = dy.ia.mul_motion(dy.s[0]);
    let d = dy.s[0].dot(u) + dy.armature + spring;
    // `diag(d, 1, 1)⁻¹` as its cofactors give it (`kn_body::spatial::inverse`).
    let by = 1.0 / d;
    let answers = !dy.locked && d.is_finite() && d.abs() > f64::MIN_POSITIVE && by.is_finite();
    dy.dinv = if answers { DMat3::from_diagonal(DVec3::new(by, d * by, d * by)) } else { DMat3::ZERO };
    dy.u[0] = u;
    dy.ia.sub_outer(u, u, dy.dinv.x_axis.x)
}

/// `U`, `D⁻¹` and what a ball passes to its parent (`turn`: a bushing's armature by axis, or springs on its
/// joint, beside its own).
fn reduce_ball(dy: &mut crate::LinkDynamics, turn: Option<DMat3>, condition: Option<f64>) -> Si {
    let anchor = ball_anchor(&dy.s);
    // The shift to the anchor (`Si::shift`), whose rotational block alone the floor below changes.
    let d = -anchor;
    let (bd, db, dc) = (crossed(&dy.ia.al, d), crossing(d, &dy.ia.al.transpose()), crossing(d, &dy.ia.ll));
    let dcd = crossed(&dc, d);
    // The floor that bounds a ball's inertia's conditioning (`BALL_CONDITION`), as inertia of the link's own
    // about its anchor: a rotational inertia with no mass, the same about every point. As an armature on the
    // joint's rate instead, it coupled the link's spin to its parent's: `q̈ = −(I + k)⁻¹ I α`, so a slender rod
    // under a heavy load on balls took 13/14 of its carrier's change of spin about its own axis, which a ball
    // carries no moment about (the round 20 review, finding 4).
    if let Some(condition) = condition {
        let aa = dy.ia.aa - bd + db - dcd;
        dy.ball_floor = condition * (aa.x_axis.x + aa.y_axis.y + aa.z_axis.z) / 3.0;
    }
    dy.ia.aa = on_diagonal(dy.ia.aa, dy.ball_floor);
    let half = dy.ia.aa - bd;
    dy.u = columns::ball_forces(&dy.ia, half, anchor);
    // D from the inertia about the anchor (where S = (I, 0)): better conditioned than `Sᵀ U`.
    let about = Si { aa: half + db - dcd, al: dy.ia.al + dc, ll: dy.ia.ll };
    let mut d = on_diagonal(about.aa, dy.armature);
    if let Some(turn) = turn {
        d += turn;
    }
    dy.dinv = inverse_unless(dy.locked, d);
    match turn {
        Some(turn) => ball_projected_by(&about, &dy.dinv, on_diagonal(turn, dy.armature)).shift(anchor),
        None => ball_projected(&about, &dy.dinv, dy.armature, anchor),
    }
}

/// `D⁻¹`, or nought for a joint its stop holds still, which answers no force (`lean.rs`).
fn inverse_unless(locked: bool, d: DMat3) -> DMat3 {
    if locked { DMat3::ZERO } else { kn_body::spatial::inverse(d).unwrap_or(DMat3::ZERO) }
}

/// `M + x I`.
fn on_diagonal(mut m: DMat3, x: f64) -> DMat3 {
    m.x_axis.x += x;
    m.y_axis.y += x;
    m.z_axis.z += x;
    m
}

/// A bushing's springs and dampers (`slide.rs`, `forces`) on its link: the ball's generalized force and armature
/// joined to the link's `(tau, armature)` (zero for a bushing: `compliance`), the slide's kept on it.
fn bushing(
    link: &mut crate::Link,
    (tau, armature): (DVec3, f64),
    pf: kn_math::DQuat,
    steps: (f64, f64),
) -> (DVec3, f64) {
    let (Some((_, desc)), JointPos::Bushing { travel, rot }, Some(slide)) =
        (&link.joint, link.q, link.slide.as_deref_mut())
    else {
        return (tau, armature);
    };
    let JointKind::Bushing(b) = desc.kind else { return (tau, armature) };
    let rates = if steps.0 > 0.0 { (slide.rate0, link.rk.qd0) } else { (slide.rate, link.qd) };
    let ((slide_tau, slide_arm), (turn_tau, turn_arm)) = if slide.mounts.is_empty() {
        crate::slide::forces(&b, (travel, rot), rates, pf, steps)
    } else {
        crate::mounts::forces(&slide.mounts, (travel, rot), rates, pf, steps)
    };
    slide.tau = slide_tau;
    slide.armature = slide_arm;
    slide.turn_armature = turn_arm;
    (tau + turn_tau, armature)
}

mod branches;
mod columns;
mod invert;
