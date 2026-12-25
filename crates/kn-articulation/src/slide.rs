//! A bushing's slide: the first of a bushing joint's two parts.
//!
//! A bushing ([`crate::JointKind::Bushing`]) lets its child move on all six axes. Its joint is two joints in series
//! through a frame of no mass: a slide on three axes, then a ball at the slide's end (as a composite joint of several
//! simpler ones is modelled through massless bodies, Featherstone, *Rigid Body Dynamics Algorithms*, 2008, section
//! 4.4; the articulated-body algorithm takes a body of no mass so long as each joint's `D` stays invertible, section
//! 7.2). The ball is the link's own joint, as any ball is (`dyn_`: its columns, `D⁻¹`, rates in `qd`); the slide is
//! kept here, with the frame between them, at the link's own reference point:
//!
//! - its rate is the frame's velocity relative to the parent's point under it, in world axes, its subspace the three
//!   world axes `(0, eₖ)`, fixed, so its velocity-product term is zero and its `U = Iᴬ S` is the frame's articulated
//!   inertia's linear columns: `Uᵀ a = (Iᴬ a)_lin`, `U x = Iᴬ (0, x)`;
//! - its position is the travel in the parent joint frame's axes (`JointPos::Bushing`), moved by the rate turned into
//!   those axes, as a ball's rotation is.
//!
//! The frame's articulated inertia is what the ball passes on; the slide passes `Iᴬ − U D⁻¹ Uᵀ` on in turn, in closed
//! form as the ball's is (`dynamics.rs`, `ball_projected`): with `D = C + K` (`C` its linear block, `K` the slide's
//! armature), `C − C D⁻¹ C = K D⁻¹ C` and `B − B D⁻¹ C = B D⁻¹ K`. Every pass over the tree that crosses a bushing
//! crosses its ball, then its slide, inward, and the slide, then the ball, outward.

use kn_body::{Si, Sv};
use kn_math::{DMat3, DQuat, DVec3};

use crate::JointPos;
use crate::joint::Bushing;

/// `q` with a bushing's travel set to `q0`'s moved by `d` (the parent joint frame's axes); any other `q` as it is.
fn with_travel(q: JointPos, q0: Option<JointPos>, d: DVec3) -> JointPos {
    match (q, q0) {
        (JointPos::Bushing { rot, .. }, Some(JointPos::Bushing { travel, .. })) => {
            JointPos::Bushing { travel: travel + d, rot }
        }
        _ => q,
    }
}

/// `q` with a bushing's travel moved by `d` (the parent joint frame's axes); any other `q` as it is.
pub(crate) fn slid(q: JointPos, d: DVec3) -> JointPos {
    match q {
        JointPos::Bushing { travel, rot } => JointPos::Bushing { travel: travel + d, rot },
        other => other,
    }
}

/// A bushing's slide and the frame of no mass at its end (module documentation).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Slide {
    /// The frame's velocity relative to the parent's point under it, world axes, m/s.
    pub rate: DVec3,
    /// The rate at the current Runge-Kutta step's start.
    pub rate0: DVec3,
    /// The weighted sum of the stages' travel rates, in the parent joint frame's axes.
    pub sum_rate: DVec3,
    /// The weighted sum of the stages' accelerations.
    pub sum_acc: DVec3,
    /// The rate the free motion ended with.
    pub rate_free: DVec3,
    /// The rate at the substep's start, for [`crate::Tree::restore_start`].
    pub rate_start: DVec3,
    /// The last Runge-Kutta stage's travel rate (the parent joint frame's axes) and acceleration.
    pub stage: (DVec3, DVec3),
    /// The frame's articulated inertia (the ball's, passed on), about the link's reference point.
    pub ia: Si,
    /// `D⁻¹ = (C + K)⁻¹`.
    pub dinv: DMat3,
    /// The springs' and dampers' generalized force on the slide, world axes.
    pub tau: DVec3,
    /// `u = τ − Sᵀ pᴬ`.
    pub uu: DVec3,
    /// The slide's acceleration.
    pub acc: DVec3,
    /// The slide's implicit armature `K`, world axes.
    pub armature: DMat3,
    /// The ball's implicit armature, world axes (a matrix: its axes' springs differ).
    pub turn_armature: DMat3,
    /// Scratch for impulse propagation: the joint-space impulse.
    pub su: DVec3,
    /// Scratch: the rate change from a propagated impulse.
    pub dqd: DVec3,
    /// The joint-space impulse pushed and not yet flushed (`sparse.rs`).
    pub pending_u: DVec3,
    /// The isolators the joint stands for, in its frame (`mounts.rs`): their forces are then its springs and dampers,
    /// in place of its [`Bushing`]'s. Empty for a bushing of its own.
    #[serde(default)]
    pub mounts: Vec<crate::Mount>,
}

impl Default for Slide {
    fn default() -> Self {
        Self {
            rate: DVec3::ZERO,
            rate0: DVec3::ZERO,
            sum_rate: DVec3::ZERO,
            sum_acc: DVec3::ZERO,
            rate_free: DVec3::ZERO,
            rate_start: DVec3::ZERO,
            stage: (DVec3::ZERO, DVec3::ZERO),
            ia: Si::ZERO,
            dinv: DMat3::ZERO,
            tau: DVec3::ZERO,
            uu: DVec3::ZERO,
            acc: DVec3::ZERO,
            armature: DMat3::ZERO,
            turn_armature: DMat3::ZERO,
            su: DVec3::ZERO,
            dqd: DVec3::ZERO,
            pending_u: DVec3::ZERO,
            mounts: Vec::new(),
        }
    }
}

impl Slide {
    /// A slide moving at `rate` (world axes).
    #[must_use]
    pub fn moving(rate: DVec3) -> Self {
        Self { rate, ..Self::default() }
    }

    /// Inward across the slide: the articulated impulse `up` reaching the frame passed on to the parent, with the
    /// slide's own joint-space impulse `own`; returns it and the slide's joint-space term `own − Sᵀ up`.
    #[must_use]
    pub fn pass_in(&self, up: Sv, own: DVec3) -> (Sv, DVec3) {
        let u = own - up.lin;
        (up + self.ia.mul_motion(Sv::new(DVec3::ZERO, self.dinv * u)), u)
    }

    /// Outward across the slide: the frame's velocity change for its parent's `dv` (at the link's reference point)
    /// and its joint-space term `u`; returns it and the slide's rate change.
    #[must_use]
    pub fn pass_out(&self, dv: Sv, u: DVec3) -> (Sv, DVec3) {
        let dq = self.dinv * (u - self.ia.mul_motion(dv).lin);
        (dv + Sv::new(DVec3::ZERO, dq), dq)
    }

    /// The operational-space terms across the slide, for an impulse `g` reaching the frame: what reaches the parent
    /// (`P g`) and the slide's own answer to it (`S D⁻¹ Sᵀ g`).
    #[must_use]
    pub fn own(&self, g: Sv) -> Sv {
        Sv::new(DVec3::ZERO, self.dinv * g.lin)
    }

    /// A Runge-Kutta step begins at the rate as it stands (`rk4.rs`).
    pub(crate) fn begin_step(&mut self) {
        self.rate0 = self.rate;
        self.sum_rate = DVec3::ZERO;
        self.sum_acc = DVec3::ZERO;
        self.stage = (DVec3::ZERO, DVec3::ZERO);
    }

    /// A stage's result: its travel rate `ṫ = R⁻¹ v` (`parent`, the parent joint frame's rotation `R`) and
    /// acceleration, added to the step's sums with `weight`.
    pub(crate) fn record(&mut self, parent: DQuat, weight: f64) {
        let travel_rate = parent.inverse() * self.rate;
        self.stage = (travel_rate, self.acc);
        self.sum_rate += travel_rate * weight;
        self.sum_acc += self.acc * weight;
    }

    /// The step's start state `q0` moved by `t` along the last stage's rates: `q` with its travel so moved, and the
    /// rate.
    pub(crate) fn at_stage(&mut self, q: JointPos, q0: Option<JointPos>, t: f64) -> JointPos {
        self.rate = self.rate0 + self.stage.1 * t;
        with_travel(q, q0, self.stage.0 * t)
    }

    /// The step's end, `h` on from `q0` along the weighted sums.
    pub(crate) fn finish_step(&mut self, q: JointPos, q0: Option<JointPos>, h: f64) -> JointPos {
        self.rate = self.rate0 + self.sum_acc * h;
        with_travel(q, q0, self.sum_rate * h)
    }

    /// Pass 2 across the slide: from the frame's articulated inertia `ia` and bias force `pa` (what the ball passes
    /// on), what the slide passes to the parent (module documentation).
    pub(crate) fn reduce(&mut self, ia: Si, pa: Sv) -> (Si, Sv) {
        self.ia = ia;
        self.dinv = kn_body::spatial::inverse(ia.ll + self.armature).unwrap_or(DMat3::ZERO);
        self.uu = self.tau - pa.lin;
        let k = self.armature;
        let sym = |m: DMat3| (m + m.transpose()) * 0.5;
        let passed = Si {
            aa: sym(ia.aa - ia.al * self.dinv * ia.al.transpose()),
            al: ia.al * self.dinv * k,
            ll: sym(k * self.dinv * ia.ll),
        };
        (passed, pa + ia.mul_motion(Sv::new(DVec3::ZERO, self.dinv * self.uu)))
    }

    /// Pass 3 across the slide: the frame's acceleration from its parent's `a` (at the link's reference point).
    pub(crate) fn accelerate(&mut self, a: Sv) -> Sv {
        self.acc = self.dinv * (self.uu - self.ia.mul_motion(a).lin);
        a + Sv::new(DVec3::ZERO, self.acc)
    }
}

/// A bushing's springs and dampers at `travel` and `rot` (in the parent joint frame's axes, turned to world axes by
/// `frame`), its rates `rates` (the slide's and the ball's, world axes): the generalized forces on the slide and the
/// ball and their implicit armatures, for a Runge-Kutta step `h` in a substep `spring`. As a hinge's or a ball's
/// (`dynamics.rs`, `compliance`): each damper is backward Euler, force `−c q̇₀` at the step's start rate with armature
/// `h c`, and each spring's force is `−k x` with armature `¼ H² k` (Newmark's average acceleration). A snubber's
/// stiffness joins its axis's past the free travel, and the armature takes the axis's stiffness where it stands.
pub(crate) fn forces(
    b: &Bushing,
    (travel, rot): (DVec3, DQuat),
    rates: (DVec3, DVec3),
    frame: DQuat,
    (h, spring): (f64, f64),
) -> ((DVec3, DMat3), (DVec3, DMat3)) {
    let s = &b.snubber;
    let k_lin = b.linear.map(kn_units::NewtonsPerMeter::value);
    let k_snub_lin = s.linear.map(kn_units::NewtonsPerMeter::value);
    let free_lin = s.travel.map(kn_units::Meters::value);
    let c_lin = b.linear_damping.map(kn_units::NewtonSecondsPerMeter::value);
    let k_ang = b.angular.map(kn_units::NewtonMetersPerRadian::value);
    let k_snub_ang = s.angular.map(kn_units::NewtonMetersPerRadian::value);
    let free_ang = s.turn.map(kn_units::Radians::value);
    let c_ang = b.angular_damping.map(kn_units::NewtonMeterSecondsPerRadian::value);
    let r = DMat3::from_quat(frame);
    let axes = |x: DVec3, k: [f64; 3], ks: [f64; 3], free: [f64; 3]| {
        let (mut f, mut tangent) = (DVec3::ZERO, DVec3::ZERO);
        for (axis, ((&kk, &kss), &gap)) in k.iter().zip(&ks).zip(&free).enumerate() {
            let xi = crate::dynamics::comp(x, axis);
            let past = kn_math::det::max(xi.abs() - gap, 0.0);
            let fi = -kk * xi - kss * past * xi.signum();
            let ki = if past > 0.0 { kk + kss } else { kk };
            f = crate::dynamics::with_comp(f, axis, fi);
            tangent = crate::dynamics::with_comp(tangent, axis, ki);
        }
        (f, tangent)
    };
    let world = |(f, tangent): (DVec3, DVec3), c: [f64; 3], rate: DVec3| {
        let damping = r * DMat3::from_diagonal(DVec3::from_array(c)) * r.transpose();
        let stiffness = r * DMat3::from_diagonal(tangent) * r.transpose();
        (r * f - damping * rate, damping * h + stiffness * (SPRING_ARMATURE * spring * spring))
    };
    let slide = axes(travel, k_lin, k_snub_lin, free_lin);
    let turn = kn_math::rotation_vector(rot);
    let (along, tangent) = axes(turn, k_ang, k_snub_ang, free_ang);
    (world(slide, c_lin, rates.0), world((moment(turn, along), tangent), c_ang, rates.1))
}
/// The moment that does the work of `f` along the parts of the rotation vector `turn`: `τ · ω = f · θ̇` for every rate `ω`,
/// so `τ = f + ½ θ × f + (1 − ½θ cot ½θ) / θ² θ × (θ × f)`, the transpose of `θ̇ = dexp⁻¹_θ(ω)` (`rk4.rs`, `dexp_inv`; the
/// closed form, Iserles et al., "Lie-group methods", *Acta Numerica* 9, 2000, appendix B). Springs of one stiffness about every
/// axis push along `θ` itself, and it is `f`. Of three, `f` taken for the moment was half `θ × f` short of it: a body
/// swinging round on such a bushing in a cone was given energy at each round, or lost it.
fn moment(turn: DVec3, f: DVec3) -> DVec3 {
    let squared = turn.length_squared();
    let share = if squared < 1e-4 {
        // Its series, whose next term is `θ⁴ / 30240`.
        1.0 / 12.0 + squared / 720.0
    } else {
        let half = 0.5 * kn_math::det::sqrt(squared);
        let (sin, cos) = kn_math::det::sin_cos(half);
        (1.0 - half * cos / sin) / squared
    };
    let once = turn.cross(f);
    f + once * 0.5 + turn.cross(once) * share
}

/// The share of `H² k` a spring adds to its joint's inertia (`dynamics.rs`, `SPRING_ARMATURE`).
pub(crate) const SPRING_ARMATURE: f64 = 0.25;

impl crate::Link {
    /// Inward across this link's joint, as the impulse response's inward pass (`sparse.rs`): from its articulated
    /// impulse `sp` and its joint-space term `su` (`τ − Sᵀ sp`), the articulated impulse it passes to its parent, at
    /// its reference point, and a bushing's slide's joint-space term (zero for any other joint).
    #[must_use]
    pub fn passed_on(&self, sp: Sv, su: DVec3) -> (Sv, DVec3) {
        let dy = &self.dyn_;
        let up = sp + crate::dynamics::u_mul(&dy.u, dy.dinv * su);
        match &self.slide {
            Some(slide) => slide.pass_in(up, DVec3::ZERO),
            None => (up, DVec3::ZERO),
        }
    }

    /// Outward across this link's joint: from its parent's velocity change `dv_parent` (at this link's reference
    /// point) and its joint-space terms `(u, u_slide)` (the slide's for a bushing), its own velocity change, its
    /// joint's rate change and its slide's.
    #[must_use]
    pub fn changed(&self, dv_parent: Sv, (u, u_slide): (DVec3, DVec3)) -> (Sv, DVec3, DVec3) {
        let (dv_parent, dq_slide) = match &self.slide {
            Some(slide) => slide.pass_out(dv_parent, u_slide),
            None => (dv_parent, DVec3::ZERO),
        };
        let dy = &self.dyn_;
        let dqd = dy.dinv * (u - crate::dynamics::ut(&dy.u, dv_parent));
        (dv_parent + crate::dynamics::u_mul(&dy.s, dqd), dqd, dq_slide)
    }
}

#[cfg(test)]
mod tests;
