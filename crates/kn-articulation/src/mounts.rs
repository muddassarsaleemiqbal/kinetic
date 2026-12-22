//! A body hung from another on several isolators: an engine on its three or four rubber or hydraulic mounts, a cab on
//! its corner mounts, a subframe on its bushes.
//!
//! Its joint is one bushing ([`crate::JointKind::Bushing`], `slide.rs`) that keeps each [`Mount`]: at a travel and a
//! turn of the joint each mount is stretched by the motion of its own point, `dᵢ = t + (R − 1) rᵢ`, along its own
//! axes, and pushes back there, so the joint's force and moment are the mounts' own, summed: their coupling of
//! travel with turn (a mount off the body's elastic centre), and each mount's snubber met at its own travel, whatever
//! mix of heave and roll brings it there. The joint has six freedoms and one place in the tree, and adds no row.
//!
//! The joint stands at the mounts' elastic centre along their principal axes (Rivin, *Passive Vibration Isolation*,
//! ASME Press 2003, on the elastic centre and mode decoupling of a mounting system). With each mount's stiffness
//! `Kᵢ` at `rᵢ` from a point, a small turn `φ` there pushes back the force `Σ Kᵢ [rᵢ]× φ`; the elastic centre is the
//! point where that coupling is symmetric, which is also where it is least in the mounts' own energy measure
//! (`½ ‖K^-½ A‖²` is stationary over the point exactly when `A`'s skew part is zero). Moving the point by `c` adds
//! `−K [c]×` to `A = Σ Kᵢ [rᵢ]×`, and `K [c]× − (K [c]×)ᵀ = [(tr K − K) c]×`, a linear system for `c`.
//!
//! **Solving.** Each stage of a step takes the mounts' forces at that stage's place, so the coupling is integrated
//! with everything else. The implicit terms (`slide.rs`: `h c + ¼ H² k`) are the mounts' own springs' and dampers',
//! summed for the travel and for the turn, without the block between the two. A stiffness is at most twice its own
//! diagonal blocks (`(x + y)ᵀ K (x + y) ≤ 2 (xᵀ K x + yᵀ K y)`), so with the inertia `M + ¼ H² K_d ≥ ⅛ H² K` no mode's
//! `(ω h)²` passes 8, the fourth-order Runge-Kutta method's bound on an undamped swing (Hairer and Wanner, *Solving
//! Ordinary Differential Equations II*, section IV.2: `|ω h| ≤ 2 √2`).
//!
//! A snubber has no implicit term: one that comes and goes with it, short of the block between travel and turn, turned
//! part of a corner's blow into a push elsewhere and gave energy (a tonne knocking on snubbers of 30 MN/m took 3.5
//! times what it brought). It is resolved instead: a step ends where one is met, and while any is engaged the steps
//! are short beside its swing (`meeting.rs`).

use kn_body::spatial::{inverse, skew};
use kn_math::{DMat3, DQuat, DVec3, det, symmetric_eigen};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, NewtonSecondsPerMeter, NewtonsPerMeter};

use crate::joint::Bushing;

/// One isolator between two bodies: a spring and a damper along each of its three axes (Yu, Naganathan and Dukkipati,
/// "A literature review of automotive vehicle engine mounting systems", *Mechanism and Machine Theory* 36(1), 2001,
/// section 3), with a snubber past each axis's free travel. Its own resistance to turning is left out, small beside
/// what its distance from the others gives.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mount {
    /// Where it stands at rest, m.
    pub at: DVec3,
    /// Its axes: `axes * X`, `Y` and `Z`.
    pub axes: DQuat,
    /// Its stiffness along its axes.
    pub stiffness: [NewtonsPerMeter; 3],
    /// Its damping along them.
    pub damping: [NewtonSecondsPerMeter; 3],
    /// Its free travel along each, either way, before its snubber is met.
    pub travel: [Meters; 3],
    /// The stiffness its snubber adds past that travel; zero for no snubber on an axis.
    pub snubber: [NewtonsPerMeter; 3],
}

impl Mount {
    /// A mount at `at` standing along `y`: `stiffness` along it and `shear` across it, each axis damped at the ratio
    /// `loss` of its stiffness at `ω` (a rubber's loss factor `η` read at one frequency: `c = η k / ω`).
    #[must_use]
    pub fn rubber(at: DVec3, stiffness: NewtonsPerMeter, shear: NewtonsPerMeter, loss: f64, omega: f64) -> Self {
        let k = [shear, stiffness, shear];
        let c = if omega > 0.0 { loss.max(0.0) / omega } else { 0.0 };
        Self {
            at,
            axes: DQuat::IDENTITY,
            stiffness: k,
            damping: k.map(|k| NewtonSecondsPerMeter::new(k.value() * c)),
            ..Self::default()
        }
    }

    /// The same mount with a snubber of `stiffness` past `travel` on every axis.
    #[must_use]
    pub fn with_snubber(mut self, travel: Meters, stiffness: NewtonsPerMeter) -> Self {
        self.travel = [travel; 3];
        self.snubber = [stiffness; 3];
        self
    }

    /// The same mount turned by `turn` (a mount canted toward the crank).
    #[must_use]
    pub fn turned(mut self, turn: DQuat) -> Self {
        self.axes = (turn * self.axes).normalize();
        self
    }

    /// Whether it is a mount: finite numbers, no stiffness, damping or travel below zero.
    fn is_valid(&self) -> bool {
        let finite = |x: f64| x.is_finite() && x >= 0.0;
        self.at.is_finite()
            && self.axes.is_finite()
            && self.axes.length_squared() > 0.5
            && self.stiffness.iter().chain(&self.snubber).all(|k| finite(k.value()))
            && self.damping.iter().all(|c| finite(c.value()))
            && self.travel.iter().all(|d| finite(d.value()))
    }

    /// Its stiffness as a matrix in the axes `at` is given in.
    fn matrix(&self, along: [f64; 3]) -> DMat3 {
        let r = DMat3::from_quat(self.axes);
        r * DMat3::from_diagonal(DVec3::from_array(along)) * r.transpose()
    }

    /// The force it puts on the body it holds, stretched by `d` at the rate `v` (its frame's axes).
    fn pull(&self, d: DVec3, v: DVec3) -> DVec3 {
        let back = self.axes.inverse();
        let (d, v) = ((back * d).to_array(), (back * v).to_array());
        let law = |axis: usize| {
            let get = |a: &[f64; 3]| a.get(axis).copied().unwrap_or(0.0);
            let (x, k) = (get(&d), get(&self.stiffness.map(NewtonsPerMeter::value)));
            let (free, ks) = (get(&self.travel.map(Meters::value)), get(&self.snubber.map(NewtonsPerMeter::value)));
            let past = det::max(x.abs() - free, 0.0);
            let c = get(&self.damping.map(NewtonSecondsPerMeter::value));
            -k * x - ks * past * x.signum() - c * get(&v)
        };
        self.axes * DVec3::new(law(0), law(1), law(2))
    }
}

/// How several mounts hold a body, as one joint: where it stands and its mounts from there.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mounting {
    /// The mounts' elastic centre, in the coordinates they were given in.
    pub centre: DVec3,
    /// Their principal axes of stiffness there: the joint's frame.
    pub frame: DQuat,
    /// The springs and dampers they add up to along and about those axes, without the coupling between them nor the
    /// snubbers: what a designer reads the six natural frequencies from.
    pub bushing: Bushing,
    /// The mounts from the centre, in the joint's frame.
    pub mounts: Vec<Mount>,
}

impl Mounting {
    /// The mounting of `mounts`, or `None` without a mount, or with one whose numbers are not finite or are below
    /// zero.
    #[must_use]
    pub fn new(mounts: &[Mount]) -> Option<Self> {
        if mounts.is_empty() || !mounts.iter().all(Mount::is_valid) {
            return None;
        }
        let stiffness = |m: &Mount| m.matrix(m.stiffness.map(NewtonsPerMeter::value));
        let count = f64::from(u32::try_from(mounts.len()).ok()?);
        let mean = mounts.iter().fold(DVec3::ZERO, |sum, m| sum + m.at) / count;
        let (total, coupling) = mounts.iter().fold((DMat3::ZERO, DMat3::ZERO), |(k, a), m| {
            let own = stiffness(m);
            (k + own, a + own * skew(m.at - mean))
        });
        let trace = total.x_axis.x + total.y_axis.y + total.z_axis.z;
        // Mounts that hold one line alone (or nothing) have no one centre: theirs is their middle.
        let moved = DMat3::from_diagonal(DVec3::splat(trace)) - total;
        let shift = if moved.determinant() > 1e-9 * trace * trace * trace { inverse(moved) } else { None };
        let centre = mean + shift.map_or(DVec3::ZERO, |m| m * axial(coupling));
        let (_, axes) = symmetric_eigen(total);
        let frame = nearest_axes(axes);
        let back = frame.inverse();
        let mounts: Vec<Mount> = mounts
            .iter()
            .map(|m| Mount { at: back * (m.at - centre), axes: (back * m.axes).normalize(), ..*m })
            .collect();
        let sum = |along: &dyn Fn(&Mount) -> [f64; 3]| {
            mounts.iter().fold((DVec3::ZERO, DVec3::ZERO), |(lin, ang), m| {
                let own = m.matrix(along(m));
                let arm = skew(m.at);
                (lin + diagonal(own), ang + diagonal(arm * own * arm.transpose()))
            })
        };
        let (k, kr) = sum(&|m| m.stiffness.map(NewtonsPerMeter::value));
        let (c, cr) = sum(&|m| m.damping.map(NewtonSecondsPerMeter::value));
        let bushing = Bushing {
            linear: k.to_array().map(NewtonsPerMeter::new),
            linear_damping: c.to_array().map(NewtonSecondsPerMeter::new),
            angular: kr.to_array().map(NewtonMetersPerRadian::new),
            angular_damping: cr.to_array().map(NewtonMeterSecondsPerRadian::new),
            ..Bushing::default()
        };
        Some(Self { centre, frame, bushing, mounts })
    }
}

/// The columns `m` as the rotation nearest the axes they are given in: which principal axis is called `x` and which
/// way it points is free, so each is named after the axis it lies closest to.
fn nearest_axes(m: DMat3) -> DQuat {
    let mut left = vec![m.x_axis, m.y_axis, m.z_axis];
    let mut take = |axis: DVec3| {
        let best = left
            .iter()
            .enumerate()
            .fold((0, -1.0), |best, (i, c)| if c.dot(axis).abs() > best.1 { (i, c.dot(axis).abs()) } else { best });
        let c = if left.is_empty() { axis } else { left.remove(best.0) };
        if c.dot(axis) < 0.0 { -c } else { c }
    };
    let x = take(DVec3::X);
    let y = take(DVec3::Y);
    DQuat::from_mat3(&DMat3::from_cols(x, y, x.cross(y))).normalize()
}

/// `a` for the skew part of `m`: `m − mᵀ = [a]×`.
fn axial(m: DMat3) -> DVec3 {
    DVec3::new(m.y_axis.z - m.z_axis.y, m.z_axis.x - m.x_axis.z, m.x_axis.y - m.y_axis.x)
}

/// A matrix's diagonal.
fn diagonal(m: DMat3) -> DVec3 {
    DVec3::new(m.x_axis.x, m.y_axis.y, m.z_axis.z)
}

/// A mount's stretch and what it pushes back with, now.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MountLoad {
    /// Its place on the body it holds, from the joint's anchor on the parent, in the parent's joint frame, m.
    pub arm: DVec3,
    /// Its stretch, in the parent's joint frame, m.
    pub stretch: DVec3,
    /// The force it puts on the body it holds, in the parent's joint frame, N.
    pub force: DVec3,
}

/// Each mount's load at the joint's `travel` and turn `rot` (the parent's joint frame's axes) and its rates `(v, w)`
/// in them: the travel's, and the turn's.
pub fn loads<'a>(
    mounts: &'a [Mount],
    (travel, rot): (DVec3, DQuat),
    (v, w): (DVec3, DVec3),
) -> impl Iterator<Item = MountLoad> + 'a {
    mounts.iter().map(move |m| {
        let arm = rot * m.at;
        let stretch = travel + arm - m.at;
        MountLoad { arm: travel + arm, stretch, force: m.pull(stretch, v + w.cross(arm)) }
    })
}

/// The mounts' forces on the joint's slide and its ball and their implicit armatures, as `slide.rs`, `forces`.
pub(crate) fn forces(
    mounts: &[Mount],
    (travel, rot): (DVec3, DQuat),
    rates: (DVec3, DVec3),
    frame: DQuat,
    (h, spring): (f64, f64),
) -> ((DVec3, DMat3), (DVec3, DMat3)) {
    let r = DMat3::from_quat(frame);
    let (v, w) = (r.transpose() * rates.0, r.transpose() * rates.1);
    let (mut slide, mut ball) = ((DVec3::ZERO, DMat3::ZERO), (DVec3::ZERO, DMat3::ZERO));
    for m in mounts {
        let arm = rot * m.at;
        let f = m.pull(travel + arm - m.at, v + w.cross(arm));
        let [cx, cy, cz] = m.damping.map(NewtonSecondsPerMeter::value);
        let a = |c: f64, k: f64| h * c + crate::slide::SPRING_ARMATURE * spring * spring * k;
        let [kx, ky, kz] = m.stiffness.map(NewtonsPerMeter::value);
        let own = m.matrix([a(cx, kx), a(cy, ky), a(cz, kz)]);
        let lever = skew(arm);
        slide = (slide.0 + f, slide.1 + own);
        ball = (ball.0 + arm.cross(f), ball.1 + lever * own * lever.transpose());
    }
    let world = |(f, a): (DVec3, DMat3)| (r * f, r * a * r.transpose());
    (world(slide), world(ball))
}

#[cfg(test)]
mod tests;
