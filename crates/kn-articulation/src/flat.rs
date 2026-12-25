//! The free motion of a tree of plain joints, stepped on a copy of what it hangs on (decisions §1382).
//!
//! The four stages of a step (`rk4.rs`) and the inertias at its end are the same equations as `dynamics.rs`'s, and the same answers but for
//! rounding. What differs is what is carried. There each link is a kilobyte that everything else reads too; each pass finds its joint's
//! frame twice from its parent's pose, and moves whole symmetric matrices to a joint's point and back. Here a link's motion and inertia are
//! about the point of its own joint: what a ball or a hinge does to them is then read off (`flat/inertia.rs`), a ball without a spring passes on
//! six numbers, and one loop outward finds the poses, the velocities, the inertias and the biases together.
//!
//! It takes hinges, sliders, balls and welds, with their springs, dampers, drives and the forces held on them. A bushing's slide, a joint
//! that leans on its stop, a link damped on its own or with a fluid's added inertia go by `dynamics.rs`, and so do the largest trees, whose
//! branches run side by side.

use core::ops::Range;

use kn_body::{Pose, Si, Sv};
use kn_math::{DMat3, DQuat, DVec3};

use crate::dynamics::{BALL_CONDITION, invert_spatial, spring_and_damper, spring_armature};
use crate::rk4::{HELD, STAGES, Smooth, dexp_inv, moved};
use crate::{Held, JointKind, JointPos, Parent, Tree};
use inertia::{Inertia, Sym, across};

mod inertia;
mod momenta;
mod omega;
mod shoved;
mod sprung;

/// How a link hangs on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Turn {
    Root,
    Ball,
    Hinge,
    Slider,
    Weld,
}

/// A link laid out for its tree's steps.
#[derive(Clone, Debug)]
struct Part {
    /// Its parent's place; `None` for what hangs from the world or flies.
    parent: Option<usize>,
    turn: Turn,
    /// Its joint's frame on its parent, or in the world.
    from: Pose,
    /// The link's axes seen from its joint's frame, and its joint's point from its centre, in its own axes.
    to: DQuat,
    pin: DVec3,
    mass: f64,
    inertia: DVec3,
    /// What acts on it, about its centre: its weight and the forces on it.
    push: Sv,
    /// The forces held on it, by their places in the tree's list.
    held: Range<usize>,
    /// Its joint's force that neither its place nor its rate changes, its spring's stiffness, its dampers' and its drive's fall by its
    /// rate, and the armature that goes by no step.
    drive: DVec3,
    stiffness: f64,
    damping: f64,
    lent: f64,
    /// Its joint's force through a step but for its spring's, and its armature.
    tau: DVec3,
    armature: f64,
    /// Springs on its joint that what it answers with has in it (`flat/sprung.rs`).
    spring: Sym,
    /// Where the step began.
    q0: JointPos,
    qd0: DVec3,
    q: JointPos,
    qd: DVec3,
    /// Its centre and axes, and those axes as a matrix.
    pose: Pose,
    axes: DMat3,
    /// Its joint's frame on its parent, turned as the parent is.
    base: DQuat,
    /// Its joint's point, or its centre where it flies, and how far that is from its parent's.
    at: DVec3,
    off: DVec3,
    /// Its hinge's or slider's axis.
    axis: DVec3,
    /// Its centre from `at`, and its own inertia about it.
    reach: DVec3,
    own: Sym,
    /// Its own bias force, and the velocity it was found at.
    bias: Sv,
    vb: Sv,
    /// Its velocity, its velocity-product acceleration, its articulated inertia and bias force, about `at`.
    v: Sv,
    c: Sv,
    ia: Inertia,
    pa: Sv,
    /// `U` of a joint of one axis, `D⁻¹`, and `u`.
    u: Sv,
    dinv: Sym,
    uu: DVec3,
    floor: f64,
    /// What a unit impulse on its joint sets that going by, the rest of the tree free to follow (`flat/omega.rs`).
    joint: Sym,
    a: Sv,
    qdd: DVec3,
    /// The last stage's rates, and the step's sums of them.
    rate: (DVec3, DVec3),
    sum: (DVec3, DVec3),
}

/// A free root's rates: velocity, angular velocity, acceleration and angular acceleration.
type Rates = [DVec3; 4];

/// A tree laid out for its steps.
#[derive(Clone, Debug, Default)]
pub(crate) struct Flat {
    parts: Vec<Part>,
    /// The tree's own list, lent for its steps.
    held: Vec<Held>,
    /// A free root's velocity.
    w: DVec3,
    v: DVec3,
    root_inverse: Si,
    /// Whether the tree stands or has moved on from where [`Flat::end`] found its inertias, and whether it still answers as they have it,
    /// its joints' own answers found from them.
    ended: bool,
    answers: bool,
    joints: bool,
    /// Whether its parts are as [`Flat::settle`] left them, their inertias found where the tree then stood.
    settled: bool,
}

/// Where a tree keeps itself laid out ([`Tree::flat`]).
#[derive(Clone, Default)]
pub struct Laid(Option<Box<Flat>>);

impl Laid {
    /// Notes that the tree's inertias are found, or its answers put back, some other way.
    pub(crate) fn left(&mut self, stands: bool) {
        if let Some(flat) = &mut self.0 {
            (flat.ended, flat.answers) = (flat.ended && stands, false);
        }
    }
}

/// `S x` for a joint about its own point.
fn along(turn: Turn, axis: DVec3, x: DVec3) -> Sv {
    match turn {
        Turn::Ball => Sv::new(x, DVec3::ZERO),
        Turn::Hinge => Sv::new(axis * x.x, DVec3::ZERO),
        Turn::Slider => Sv::new(DVec3::ZERO, axis * x.x),
        Turn::Weld | Turn::Root => Sv::ZERO,
    }
}

impl Part {
    /// Whose joint stands at `q` with the rate `qd`, or that flies at `pose`; all else of it nought.
    fn at_rest(q: JointPos, qd: DVec3, pose: Pose) -> Self {
        Self {
            parent: None,
            turn: Turn::Root,
            from: Pose::IDENTITY,
            to: DQuat::IDENTITY,
            pin: DVec3::ZERO,
            mass: 0.0,
            inertia: DVec3::ZERO,
            push: Sv::ZERO,
            held: 0..0,
            drive: DVec3::ZERO,
            stiffness: 0.0,
            damping: 0.0,
            lent: 0.0,
            tau: DVec3::ZERO,
            armature: 0.0,
            spring: Sym::splat(0.0),
            q0: q,
            qd0: qd,
            q,
            qd,
            pose,
            axes: DMat3::IDENTITY,
            base: DQuat::IDENTITY,
            at: DVec3::ZERO,
            off: DVec3::ZERO,
            axis: DVec3::ZERO,
            reach: DVec3::ZERO,
            own: Sym::splat(0.0),
            bias: Sv::ZERO,
            vb: Sv::ZERO,
            v: Sv::ZERO,
            c: Sv::ZERO,
            ia: Inertia::ZERO,
            pa: Sv::ZERO,
            u: Sv::ZERO,
            dinv: Sym::splat(0.0),
            uu: DVec3::ZERO,
            floor: 0.0,
            joint: Sym::splat(0.0),
            a: Sv::ZERO,
            qdd: DVec3::ZERO,
            rate: (DVec3::ZERO, DVec3::ZERO),
            sum: (DVec3::ZERO, DVec3::ZERO),
        }
    }

    /// Begins a step of `h` where it stands. Its dampers are backward Euler: they read the rate it begins with (`dynamics.rs`, `velocity`).
    fn begin(&mut self, h: f64) {
        (self.q0, self.qd0) = (self.q, self.qd);
        self.sum = (DVec3::ZERO, DVec3::ZERO);
        self.rate = (DVec3::ZERO, DVec3::ZERO);
        self.tau = self.drive - self.qd * self.damping;
        self.armature = h * self.damping + self.lent;
    }

    /// Stands it where its joint and `on`, its parent, take it, with its velocity, inertia and bias there; `root` a flying one's velocity.
    #[inline]
    fn stand(&mut self, on: Option<&Self>, root: Sv, held: &[Held]) {
        if self.turn == Turn::Root {
            (self.at, self.axes) = (self.pose.position, DMat3::from_quat(self.pose.rotation));
            (self.v, self.c) = (root, Sv::ZERO);
        } else {
            let (base, point) = on.map_or((self.from.rotation, self.from.position), |on| {
                (on.pose.rotation * self.from.rotation, on.pose.position + on.axes * self.from.position)
            });
            let (turned, slid) = match self.q {
                JointPos::Angle(a) => (base * DQuat::from_rotation_x(a), 0.0),
                JointPos::Rot(r) => (base * r, 0.0),
                JointPos::Travel(d) => (base, d),
                JointPos::None | JointPos::Bushing { .. } => (base, 0.0),
            };
            self.base = base;
            self.pose.rotation = turned * self.to;
            self.axes = DMat3::from_quat(self.pose.rotation);
            if matches!(self.turn, Turn::Hinge | Turn::Slider) {
                self.axis = turned * DVec3::X;
            }
            self.at = point + self.axis * slid;
            self.pose.position = self.at - self.axes * self.pin;
            let v = on.map_or(Sv::ZERO, |on| {
                self.off = self.at - on.at;
                on.v.shift_motion(self.off)
            });
            let own = along(self.turn, self.axis, self.qd);
            self.v = v + own;
            self.c = match self.turn {
                // A ball's axes are the world's and move only with its point: `Ṡ q̇ = (0, ṗ × q̇)`. The others' are its body's.
                Turn::Ball => Sv::new(DVec3::ZERO, v.lin.cross(self.qd)),
                Turn::Hinge => Sv::new(self.v.ang.cross(own.ang), self.v.lin.cross(own.ang)),
                Turn::Slider => Sv::new(DVec3::ZERO, self.v.ang.cross(own.lin)),
                Turn::Weld | Turn::Root => Sv::ZERO,
            };
        }
        let r = self.pose.position - self.at;
        let own = Sym::turned(&self.axes, self.inertia);
        self.ia = Inertia::rigid(self.mass, r, own);
        let mut push = self.push;
        for k in held.get(self.held.clone()).unwrap_or_default() {
            push += Sv::new((self.axes * k.local).cross(k.force) + k.moment, k.force);
        }
        let (w, u) = (self.v.ang, self.v.lin);
        let p = (u + w.cross(r)) * self.mass;
        let l = own.mul(w) + r.cross(p);
        (self.reach, self.own, self.vb) = (r, own, self.v);
        self.pa = Sv::new(w.cross(l) + u.cross(p) - push.ang - r.cross(push.lin), w.cross(p) - push.lin);
        self.bias = self.pa;
    }

    /// Its joint's force: what is on it whatever its angle, and its spring's.
    fn force(&self) -> DVec3 {
        if self.stiffness == 0.0 {
            return self.tau;
        }
        let x = match self.q {
            JointPos::Angle(a) | JointPos::Travel(a) => DVec3::new(a, 0.0, 0.0),
            JointPos::Rot(r) => self.base * kn_math::rotation_vector(r),
            JointPos::None | JointPos::Bushing { .. } => DVec3::ZERO,
        };
        self.tau - x * self.stiffness
    }

    /// Finds what its joint answers with, a ball's floor `condition` of its mean inertia, and gives what it passes to `parent`.
    #[inline]
    fn pass(&mut self, condition: f64, parent: Option<&mut Self>) {
        let tau = self.force();
        match self.turn {
            Turn::Root => {}
            Turn::Ball => {
                self.floor = condition * self.ia.aa.trace() / 3.0;
                self.ia.aa.on += DVec3::splat(self.floor);
                let ia = &self.ia;
                self.spring = Sym::splat(0.0);
                self.dinv = ia.aa.plus(Sym::splat(self.armature)).inverse();
                self.uu = tau - self.pa.ang;
                let Some(parent) = parent else { return };
                let (x, turn) = (self.dinv.times(&ia.al), self.dinv.mul(self.uu));
                let less = across(&ia.al, &x);
                let ll = Sym { on: ia.ll.on - less.on, off: ia.ll.off - less.off };
                let al = &ia.al;
                let lin = DVec3::new(al.x_axis.dot(turn), al.y_axis.dot(turn), al.z_axis.dot(turn));
                let mut up = Sv::new(self.pa.ang + ia.aa.mul(turn), self.pa.lin + lin + ll.mul(self.c.lin));
                if self.armature == 0.0 {
                    parent.ia.add_mass(&ll, self.off);
                } else {
                    let aa = Sym::mean(&(ia.aa.times(&self.dinv.whole()) * self.armature));
                    let al = x * self.armature;
                    up.ang += al * self.c.lin;
                    parent.ia.add_from(&Inertia { aa, al, ll }, self.off);
                }
                parent.pa += up.shift_force(self.off);
            }
            Turn::Hinge | Turn::Slider | Turn::Weld => {
                let by = self.pass_axis(0.0);
                let s = along(self.turn, self.axis, DVec3::X);
                self.uu = tau - DVec3::new(s.dot(self.pa), 0.0, 0.0);
                let Some(parent) = parent else { return };
                let up = if by == 0.0 { self.ia } else { self.ia.less(self.u, by) };
                let force = self.pa + up.mul(self.c) + self.u * (by * self.uu.x);
                parent.ia.add_from(&up, self.off);
                parent.pa += force.shift_force(self.off);
            }
        }
    }

    /// Finds `U` and `D⁻¹` of a joint of one axis with `spring` on it beside its armature, and gives `1 / D`, nought where it does not move.
    fn pass_axis(&mut self, spring: f64) -> f64 {
        if self.turn == Turn::Weld {
            self.u = Sv::ZERO;
            return 0.0;
        }
        let s = along(self.turn, self.axis, DVec3::X);
        self.u = self.ia.mul(s);
        let d = s.dot(self.u) + self.armature + spring;
        let by = 1.0 / d;
        let by = if d.is_finite() && d.abs() > f64::MIN_POSITIVE && by.is_finite() { by } else { 0.0 };
        self.dinv = Sym { on: DVec3::new(by, d * by, d * by), off: DVec3::ZERO };
        by
    }

    /// Its `U`, about its centre, and its `D⁻¹`, as [`crate::LinkDynamics`] has them.
    fn answers(&self) -> ([Sv; 3], DMat3) {
        let about = |f: Sv| f.shift_force(-self.reach);
        match self.turn {
            Turn::Ball => {
                let (aa, al) = (self.ia.aa.whole(), self.ia.al.transpose());
                let column = |a: DVec3, l: DVec3| about(Sv::new(a, l));
                let u = [column(aa.x_axis, al.x_axis), column(aa.y_axis, al.y_axis), column(aa.z_axis, al.z_axis)];
                (u, self.dinv.whole())
            }
            Turn::Hinge | Turn::Slider => ([about(self.u), Sv::ZERO, Sv::ZERO], self.dinv.whole()),
            Turn::Root | Turn::Weld => ([Sv::ZERO; 3], DMat3::IDENTITY),
        }
    }

    /// Its acceleration from its parent's, about its own point.
    #[inline]
    fn accelerate(&mut self, on: Sv) {
        let a = on + self.c;
        self.qdd = match self.turn {
            Turn::Ball => self.dinv.mul(self.uu - self.ia.aa.mul(a.ang) - self.ia.al * a.lin),
            Turn::Hinge | Turn::Slider => DVec3::new(self.dinv.on.x * (self.uu.x - self.u.dot(a)), 0.0, 0.0),
            Turn::Weld | Turn::Root => DVec3::ZERO,
        };
        self.a = a + along(self.turn, self.axis, self.qdd);
    }
}

impl Flat {
    /// `tree` laid out for steps through a substep `h`, or `None` where it is not all plain joints.
    pub(crate) fn of(tree: &mut Tree, statics: &[Pose], g: DVec3, h: f64) -> Option<Box<Self>> {
        let mut flat = tree.flat.0.take().unwrap_or_default();
        flat.parts.clear();
        flat.parts.reserve(tree.links.len());
        let mut held = 0;
        for (i, l) in tree.links.iter().enumerate() {
            if l.slide.is_some() || !l.damping.is_zero() || !l.added.is_zero() || l.dyn_.locked {
                return None;
            }
            let (parent, on) = match l.parent {
                Parent::Free => (None, Pose::IDENTITY),
                Parent::World(s) => (None, statics.get(s).copied()?),
                Parent::Link(p) => (Some(p), Pose::IDENTITY),
            };
            let desc = l.joint.as_ref().map(|j| &j.1);
            let turn = match (desc.map(|d| d.kind), l.parent) {
                (None, Parent::Free) => Turn::Root,
                (Some(JointKind::Ball), Parent::Link(_) | Parent::World(_)) => Turn::Ball,
                (Some(JointKind::Hinge { .. }), Parent::Link(_) | Parent::World(_)) => Turn::Hinge,
                (Some(JointKind::Slider { .. }), Parent::Link(_) | Parent::World(_)) => Turn::Slider,
                (Some(JointKind::Fixed), Parent::Link(_) | Parent::World(_)) => Turn::Weld,
                _ => return None,
            };
            // The held forces are sorted by link.
            let start = held + tree.held.get(held..)?.iter().take_while(|k| k.link < i).count();
            held = start + tree.held.get(start..)?.iter().take_while(|k| k.link == i).count();
            let tau: DVec3 = tree.held.get(start..held)?.iter().map(|k| k.tau).sum();
            let dy = &l.dyn_;
            // One-axis joints alone have a drive's damping, taken as a damper's is (`dynamics.rs`, `velocity`).
            let one = matches!(turn, Turn::Hinge | Turn::Slider);
            let (stiffness, damping) = desc.map_or((0.0, 0.0), spring_and_damper);
            let damping = damping + if one { dy.drive_damping } else { 0.0 };
            flat.parts.push(Part {
                parent,
                turn,
                from: desc.map_or(Pose::IDENTITY, |d| on.compose(&crate::kinematics::parent_frame(d))),
                to: desc.map_or(DQuat::IDENTITY, |d| d.frame_child.inverse()),
                pin: desc.map_or(DVec3::ZERO, |d| d.anchor_child),
                mass: l.mass,
                inertia: l.inertia,
                push: Sv::new(l.torque, g * l.mass + l.force),
                held: start..held,
                drive: tau + DVec3::new(dy.drive, 0.0, 0.0),
                stiffness,
                damping,
                lent: desc.map_or(0.0, |d| spring_armature(d, h) + dy.geometric),
                ..Part::at_rest(l.q, l.qd, l.pose)
            });
        }
        (flat.w, flat.v) = (tree.root_w, tree.root_v);
        (flat.ended, flat.answers, flat.joints, flat.settled) = (false, false, false, false);
        flat.held = core::mem::take(&mut tree.held);
        Some(flat)
    }

    /// `tree` as it was laid out for its free motion through this substep, moved on to where it stands now; else [`Flat::of`].
    pub(crate) fn again(tree: &mut Tree, statics: &[Pose], g: DVec3, h: f64) -> Option<Box<Self>> {
        let Some(mut flat) = tree.flat.0.take().filter(|flat| flat.ended && flat.parts.len() == tree.links.len())
        else {
            return Self::of(tree, statics, g, h);
        };
        for (p, l) in flat.parts.iter_mut().zip(&tree.links) {
            (p.q, p.qd, p.pose) = (l.q, l.qd, l.pose);
        }
        (flat.w, flat.v) = (tree.root_w, tree.root_v);
        (flat.ended, flat.answers, flat.joints, flat.settled) = (false, false, false, false);
        flat.held = core::mem::take(&mut tree.held);
        Some(flat)
    }

    /// Finds every link's place, velocity, inertia and bias, root to leaves.
    fn stand(&mut self) {
        let root = Sv::new(self.w, self.v);
        for i in 0..self.parts.len() {
            let (before, after) = self.parts.split_at_mut(i);
            let Some(part) = after.first_mut() else { return };
            part.stand(part.parent.and_then(|p| before.get(p)), root, &self.held);
        }
    }

    /// Finds what every joint answers with, leaves to root, each ball's floor `condition` of its mean inertia; false if a flying root's inertia is singular.
    fn pass(&mut self, condition: f64) -> bool {
        for i in (0..self.parts.len()).rev() {
            let (before, after) = self.parts.split_at_mut(i);
            let Some(part) = after.first_mut() else { return false };
            part.pass(condition, part.parent.and_then(|p| before.get_mut(p)));
        }
        let Some(root) = self.parts.first().filter(|r| r.turn == Turn::Root) else { return true };
        let ia = &root.ia;
        let Some(inverse) = invert_spatial(&Si { aa: ia.aa.whole(), al: ia.al, ll: ia.ll.whole() }) else {
            return false;
        };
        self.root_inverse = inverse;
        true
    }

    /// Finds every joint's acceleration, root to leaves.
    fn accelerate(&mut self) {
        for i in 0..self.parts.len() {
            let (before, after) = self.parts.split_at_mut(i);
            let Some(part) = after.first_mut() else { return };
            if part.turn == Turn::Root {
                part.a = -self.root_inverse.mul_motion(part.pa);
                continue;
            }
            let on = part.parent.and_then(|p| before.get(p));
            part.accelerate(on.map_or(Sv::ZERO, |on| on.a.shift_motion(part.off)));
        }
    }

    /// Puts it where its step began, moved by `t` along the last stage's rates.
    fn go(&mut self, t: f64, (pose, w, v): (Pose, DVec3, DVec3), rates: &Rates) {
        for p in &mut self.parts {
            p.q = moved(p.q0, p.rate.0 * t);
            p.qd = p.qd0 + p.rate.1 * t;
        }
        self.fly(t, (pose, w, v), rates);
    }

    /// Moves a flying root's place and velocity, `(pose, w, v)`, by `t` along `rates`.
    fn fly(&mut self, t: f64, (pose, w, v): (Pose, DVec3, DVec3), rates: &Rates) {
        let Some(root) = self.parts.first_mut().filter(|r| r.turn == Turn::Root) else { return };
        let [velocity, turning, a, alpha] = *rates;
        root.pose =
            Pose::new(pose.position + velocity * t, (DQuat::from_scaled_axis(turning * t) * pose.rotation).normalize());
        (self.v, self.w) = (v + a * t, w + alpha * t);
    }

    /// One step of `h`, as [`Tree::rk4_step`] takes it. False if an inertia was singular.
    #[must_use]
    pub(crate) fn step(&mut self, h: f64, smooth: Smooth) -> bool {
        self.parts.iter_mut().for_each(|p| p.begin(h));
        let start = (self.parts.first().map_or(Pose::IDENTITY, |r| r.pose), self.w, self.v);
        let (mut root, mut sum) = ([DVec3::ZERO; 4], [DVec3::ZERO; 4]);
        for (k, &(c, weight)) in STAGES.iter().enumerate() {
            let theta_root = root[1] * (c * h);
            // Each ball's turn since the step began, in its joint's axes, stands in its rate until that is found again.
            if k > 0 {
                self.go(c * h, start, &root);
            }
            self.stand();
            if !self.pass(BALL_CONDITION) {
                return false;
            }
            self.accelerate();
            let (mut turns, mut change) = (self.w.length_squared(), 0.0);
            for p in &mut self.parts {
                let qd =
                    if p.turn == Turn::Ball { dexp_inv(p.rate.0 * (c * h), p.base.inverse() * p.qd) } else { p.qd };
                turns = kn_math::det::max(turns, p.v.ang.length_squared());
                change = kn_math::det::max(change, (p.qdd - p.rate.1).length_squared());
                p.rate = (qd, p.qdd);
                p.sum = (p.sum.0 + qd * weight, p.sum.1 + p.qdd * weight);
            }
            let was = root;
            if let Some(r) = self.parts.first().filter(|r| r.turn == Turn::Root) {
                // The centre's own acceleration, not that of the link's points passing where it is (RBDA eq. 2.40).
                root = [self.v, dexp_inv(theta_root, self.w), r.a.lin + self.w.cross(self.v), r.a.ang];
            }
            if k == 1 && smooth == Smooth::Held {
                let [_, _, a, alpha] = root;
                change = kn_math::det::max(change, (a - was[2]).length_squared());
                change = kn_math::det::max(change, (alpha - was[3]).length_squared());
                if h * h * kn_math::det::sqrt(turns * change) / 3.0 <= HELD {
                    self.parts.iter_mut().for_each(|p| p.sum = p.rate);
                    sum = root;
                    break;
                }
            }
            for (s, r) in sum.iter_mut().zip(&root) {
                *s += *r * weight;
            }
        }
        self.parts.iter_mut().for_each(|p| p.rate = p.sum);
        self.go(h, start, &sum);
        self.parts.iter().all(|p| p.qd.is_finite())
    }

    /// Finds the inertias where it stands, for a solve over a substep `h`; false if they are singular.
    #[must_use]
    pub(crate) fn end(&mut self, h: f64) -> bool {
        self.parts.iter_mut().for_each(|p| p.armature = h * p.damping + p.lent);
        self.stand();
        let found = self.pass(BALL_CONDITION);
        (self.ended, self.answers, self.joints) = (found, found, false);
        found
    }

    /// Gives `tree` its joints' rates and accelerations as the last step left them, which the next one's length hangs on.
    pub(crate) fn tell(&self, tree: &mut Tree) {
        tree.root_w = self.w;
        for (l, p) in tree.links.iter_mut().zip(&self.parts) {
            (l.qd, l.dyn_.qdd) = (p.qd, p.qdd);
        }
    }

    /// Gives `tree` back what it lent, its links left as they were.
    pub(crate) fn give_up(mut self: Box<Self>, tree: &mut Tree) {
        tree.held = core::mem::take(&mut self.held);
        tree.flat.0 = Some(self);
    }

    /// Puts the links' places, velocities and answers into `tree`, about their centres, and gives it back what it lent.
    pub(crate) fn put_into(self: Box<Self>, tree: &mut Tree) {
        (tree.root_w, tree.root_v, tree.root_sv) = (self.w, self.v, Sv::new(self.w, self.v));
        tree.root_ia_inv = self.root_inverse;
        for (l, p) in tree.links.iter_mut().zip(&self.parts) {
            // From the joint's point to the centre, and the other way.
            let r = p.reach;
            (l.q, l.qd, l.pose, l.v) = (p.q, p.qd, p.pose, p.v.shift_motion(r));
            let dy = &mut l.dyn_;
            (dy.at, dy.armature, dy.ball_floor) = (p.pose.position, p.armature, p.floor);
            (dy.u, dy.dinv) = p.answers();
            let mut s = [Sv::ZERO; 3];
            dy.n = match p.turn {
                Turn::Ball => {
                    let turned = |e: DVec3| Sv::new(e, r.cross(e) * -1.0);
                    s = [turned(DVec3::X), turned(DVec3::Y), turned(DVec3::Z)];
                    3
                }
                Turn::Hinge | Turn::Slider => {
                    s[0] = along(p.turn, p.axis, DVec3::X).shift_motion(r);
                    1
                }
                Turn::Root | Turn::Weld => 0,
            };
            dy.s = s;
        }
        self.give_up(tree);
    }
}

impl Tree {
    /// The steps of [`Tree::integrate_free`] and what it leaves at their end, on the tree laid out as `flat`, its `leaves` and `children` as
    /// [`Tree::step_length`] reads them.
    pub(crate) fn integrate_flat(
        &mut self,
        mut flat: Box<Flat>,
        h: f64,
        (leaves, children): (&[bool], &[usize]),
        smooth: Smooth,
    ) -> bool {
        let mut left = h;
        while left > 0.0 {
            let dt = self.step_length(h, left, (leaves, children));
            if !flat.step(dt, smooth) {
                flat.give_up(self);
                return false;
            }
            left -= dt;
            if left > 0.0 {
                flat.tell(self);
            }
        }
        if !flat.end(h) {
            flat.give_up(self);
            return false;
        }
        flat.put_into(self);
        for l in &mut self.links {
            (l.rk.qd_free, l.rk.rot_free, l.rk.w_free) = (l.qd, l.pose.rotation, l.v.ang);
        }
        (self.root_rk.w_free, self.root_rk.v_free) = (self.root_w, self.root_v);
        true
    }
}

#[cfg(test)]
mod tests;
