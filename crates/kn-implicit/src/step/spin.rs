//! The gyroscopic term of a part that turns.
//!
//! A body's spin obeys `I ω̇ + ω × I ω = τ` in the world's axes. The term is no potential's and its slope is skew, so taken
//! whole it would make the system unsymmetric, and it has none of a sparse symmetric factorisation's cheapness. Three ways
//! to have it, each with its price:
//!
//! - **At the start alone** it is exact for a wheel its axle holds, and a free top's nodding grows by `√(1 + (h ν)²)` a step,
//!   `ν = (I_s / I_t) ω`.
//! - **At the end**, as games take it (Catto, "Numerical Methods", GDC 2015), nothing grows, but what a wheel's axle has
//!   put into its turn is damped away by the same share each step, and is a drag on the machine that carries it; a fast
//!   gyroscope falls over. A loose body, and one too fast for the third way, takes this one.
//! - **Half way** ([`Turning`]), the midpoint rule: `A (ω₁ − ω₀) = h (τ − ω₀ × I ω₀) + Jᵀλ`, `A = I + ½ h ([ω₀]× I − [I ω₀]×)`.
//!   It neither damps nor feeds a nodding top. `A⁻¹` is a symmetric part and a skew one. The symmetric part's inverse
//!   stands in the system as the body's inertia, stiffer across its spin by `1 + (½ h ν)²`; the skew part acts on what
//!   the body's joints and rows put on it in the step before. Under a steady load that is the same thing, and after a
//!   blow it is the blow's own, one step late, so nothing is lost or made. It draws in while `½ h ν` is under one.

#[cfg(test)]
mod tests;

use kn_math::{DMat3, DVec3};

use crate::body::Body;
use crate::motion::{Motion, calm};
use crate::solver::Solver;

/// The most the skew part may be beside the symmetric one, `½ h ν`: 430 rad/s of a disc at 240 Hz. A top's slow turn is
/// then 13 % too fast (3 % at half the step, 0.7 % at a quarter).
const MOST: f64 = 0.9;
/// The sine of the angle between a rotor's spin and its momentum under which it turns about its own axis alone.
const ALIGNED: f64 = 1e-6;

/// A body that turns fast in this step.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Fast {
    pub body: usize,
    pub goes: Motion,
    /// `None` for one whose gyroscopic term is not taken half way.
    pub turning: Option<Turning>,
    /// What its joints, rows and contacts turned it with, N m s, known at the step's end.
    pub borne: DVec3,
}

/// Body `i`'s entry in the list of the fast ones.
pub(crate) fn find(fast: &[Fast], i: usize) -> Option<&Fast> {
    fast.binary_search_by_key(&i, |f| f.body).ok().and_then(|at| fast.get(at))
}

impl Solver {
    /// Lists the bodies that turn fast as a step of `h` begins; the last list tells what each was turned with.
    pub(super) fn find_fast(&mut self, h: f64) {
        let last = core::mem::take(&mut self.fast);
        // A loose body has no joint to go astray in, and takes its gyroscopic term at the step's end.
        let on = self.bodies.iter().zip(&self.group_of).enumerate().filter(|(_, (b, g))| b.fixed || g.is_some());
        self.fast = on
            .filter(|(_, (b, _))| !calm(b.w, h))
            .map(|(i, (b, g))| {
                let borne = find(&last, i).map_or(DVec3::ZERO, |f| f.borne);
                let goes = Motion::new(b, self.axles.get(i).copied().flatten(), h);
                Fast { body: i, goes, turning: g.and_then(|_| Turning::new(b, borne, h)), borne: DVec3::ZERO }
            })
            .collect();
    }
}

/// A turning body as the system takes it.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Turning {
    /// The inertia it stands in the system with, world axes.
    pub inertia: DMat3,
    /// The spin it would have at the step's end were nothing to hold it.
    pub aims: DVec3,
}

impl Turning {
    /// Body `b` over a step of `h`, its spin half way; `None` for one with no gyroscopic term, or one that turns too fast.
    fn new(b: &Body, borne: DVec3, h: f64) -> Option<Self> {
        let (back, inertia, odd) = halves(b, h)?;
        let beside = beside(&inertia, &odd);
        if beside.is_nan() || beside > MOST {
            return None;
        }
        let held = b.world_inertia() * b.w;
        let aims = b.w + back * ((b.ext_torque - b.w.cross(held)) * h) + odd * borne;
        Some(Self { inertia, aims })
    }

    /// What its joints, rows and contacts put on it, N m s, where it came out turning at `w`.
    pub(super) fn borne(&self, w: DVec3) -> DVec3 {
        self.inertia * (w - self.aims)
    }
}

/// `A⁻¹` of body `b` over a step of `h`, its symmetric part's inverse and its skew part; `None` for one with no gyroscopic term.
fn halves(b: &Body, h: f64) -> Option<(DMat3, DMat3, DMat3)> {
    if b.w == DVec3::ZERO || b.extra_mass > 0.0 || round(&b.inertia) {
        return None;
    }
    let inertia = b.world_inertia();
    let a = inertia + (skew(b.w) * inertia - skew(inertia * b.w)) * (0.5 * h);
    if a.determinant().abs() <= 0.0 {
        return None;
    }
    let back = a.inverse();
    let (even, odd) = ((back + back.transpose()) * 0.5, (back - back.transpose()) * 0.5);
    Some((back, even.inverse(), odd))
}

/// `½ h ν`: how much of it the skew part is beside the symmetric one. A skew matrix of size `κ` has two entries of it.
fn beside(inertia: &DMat3, odd: &DMat3) -> f64 {
    let m = *inertia * *odd;
    let size: f64 = [m.x_axis, m.y_axis, m.z_axis].iter().map(|c| c.length_squared()).sum();
    kn_math::det::sqrt(0.5 * size)
}

/// How many steps in place of one of `h` body `b` needs for its spin to be taken half way in each: one for a rotor that turns about its own
/// axis and no other, however fast.
pub(crate) fn needs(b: &Body, h: f64) -> f64 {
    if calm(b.w, h) {
        return 1.0;
    }
    let held = b.world_inertia() * b.w;
    if b.w.cross(held).length() <= ALIGNED * b.w.length() * held.length() {
        return 1.0;
    }
    halves(b, h).map_or(1.0, |(_, inertia, odd)| beside(&inertia, &odd) / MOST)
}

/// The skew matrix of `a` (`[a]× b = a × b`).
fn skew(a: DVec3) -> DMat3 {
    DMat3::from_cols(DVec3::new(0.0, a.z, -a.y), DVec3::new(-a.z, 0.0, a.x), DVec3::new(a.y, -a.x, 0.0))
}

/// Whether the inertia is the same about every axis: it has no gyroscopic term.
fn round(m: &DMat3) -> bool {
    m.x_axis.y == 0.0
        && m.x_axis.z == 0.0
        && m.y_axis.x == 0.0
        && m.y_axis.z == 0.0
        && m.z_axis.x == 0.0
        && m.z_axis.y == 0.0
        && m.x_axis.x == m.y_axis.y
        && m.y_axis.y == m.z_axis.z
}

/// The angular velocity after the gyroscopic term over `h`, implicitly: one Newton step on
/// `I (ω − ω₀) + h ω × I ω = 0` in the body's frame (Catto, "Numerical Methods", GDC 2015).
pub(super) fn damped(b: &Body, h: f64) -> DVec3 {
    let inertia = b.inertia + b.extra_inertia;
    if b.w == DVec3::ZERO || round(&inertia) {
        return b.w;
    }
    let r = DMat3::from_quat(b.q);
    let w = r.transpose() * b.w;
    let iw = inertia * w;
    let f = w.cross(iw) * h;
    if calm(b.w, h) {
        return if inertia.determinant().abs() > 0.0 { b.w - r * (inertia.inverse() * f) } else { b.w };
    }
    let j = inertia + (skew(w) * inertia - skew(iw)) * h;
    if j.determinant().abs() <= 0.0 {
        return b.w;
    }
    r * (w - j.inverse() * f)
}
