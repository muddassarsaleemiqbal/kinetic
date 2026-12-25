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
//!   gyroscope falls over. Only what cargo has been merged into takes this one.
//! - **Half way** ([`Turning`]), the midpoint rule: `A (ω₁ − ω₀) = h (τ − G(ω₀)) + Jᵀλ`, `A = I + ½ h G'(ω₀)`, `G` the term
//!   ([`gyroscopic`]). It neither damps nor feeds a nodding top, however fast. `A⁻¹` is a symmetric part and a skew one. The
//!   symmetric part's inverse stands in the system as the body's inertia, stiffer across its spin by `1 + (½ h ν)²`; the skew
//!   part acts on what the body's joints and rows have put on it in the steps before ([`follows`]). Under a steady load that is the
//!   same thing, and after a blow it is the blow's own, some steps late, so nothing is lost or made.

#[cfg(test)]
mod tests;

use kn_math::{DMat3, DVec3};

use crate::body::Body;
use crate::motion::{Motion, calm};
use crate::solver::Solver;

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
                let axle = self.axles.get(i).copied().flatten();
                let turning = g.and_then(|_| Turning::new((b, axle), borne, h));
                Fast { body: i, goes: Motion::new(b, axle, h), turning, borne: DVec3::ZERO }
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
    /// What the step before left it to be taken as turned with, and how far what it is then turned with moves that.
    last: DVec3,
    follows: DMat3,
}

impl Turning {
    /// Body `b` over a step of `h`, its spin half way; `None` for one with no gyroscopic term.
    fn new((b, axle): (&Body, Option<DVec3>), borne: DVec3, h: f64) -> Option<Self> {
        let (back, inertia, odd) = halves((b, axle), h)?;
        let beside = beside(&inertia, &odd);
        if !beside.is_finite() {
            return None;
        }
        let (held, _) = gyroscopic((b, &b.world_inertia()), axle);
        let aims = b.w + back * ((b.ext_torque - held) * h) + odd * borne;
        Some(Self { inertia, aims, last: borne, follows: follows(&(inertia * odd), beside) })
    }

    /// What the next step takes its joints, rows and contacts to turn it with, N m s, where they left it turning at `w` and took up `more`
    /// of it themselves.
    pub(super) fn borne(&self, w: DVec3, more: DVec3) -> DVec3 {
        self.last + self.follows * (self.inertia * (w - self.aims) + more - self.last)
    }
}

/// What it takes to turn body `b` steadily at the speed it has, N m, and that torque's slope with the speed, world axes:
/// `ω × I ω` for one that is on no axle, whose speed stays as it is in the world while it turns. One on an axle takes its
/// spin round with it (`motion::carried`), so its speed changes by `r × ω` as well, `r` the turn of its axle: `I (r × ω)` more.
/// For a round rotor the two make `r × I_s ω_s`.
fn gyroscopic((b, inertia): (&Body, &DMat3), axle: Option<DVec3>) -> (DVec3, DMat3) {
    let inertia = *inertia;
    let held = inertia * b.w;
    let (torque, slope) = (b.w.cross(held), skew(b.w) * inertia - skew(held));
    let Some(axle) = axle else { return (torque, slope) };
    let along = b.q * axle;
    let round = b.w - along * b.w.dot(along);
    let across = DMat3::IDENTITY - DMat3::from_cols(along * along.x, along * along.y, along * along.z);
    (torque + inertia * round.cross(b.w), slope + inertia * (skew(round) - skew(b.w) * across))
}

/// Whether body `b` has a gyroscopic term at all.
fn plain((b, axle): (&Body, Option<DVec3>), inertia: &DMat3) -> bool {
    b.w == DVec3::ZERO || (axle.is_none() && round(inertia))
}

/// `A⁻¹` of body `b` on its axle over a step of `h`, its symmetric part's inverse and its skew part; `None` for one with no
/// gyroscopic term, and for one that tumbles so fast, about an axis it is not round about, that `A` is not [`firm`].
fn halves((b, axle): (&Body, Option<DVec3>), h: f64) -> Option<(DMat3, DMat3, DMat3)> {
    if b.extra_mass > 0.0 || plain((b, axle), &b.inertia) {
        return None;
    }
    let inertia = b.world_inertia();
    let a = inertia + gyroscopic((b, &inertia), axle).1 * (0.5 * h);
    if !firm(&(a - inertia * 0.5)) {
        return None;
    }
    let back = a.inverse();
    let (even, odd) = ((back + back.transpose()) * 0.5, (back - back.transpose()) * 0.5);
    Some((back, even.inverse(), odd))
}

/// How a turning body's load is followed from step to step. The skew part acts on the load of the step before, `x`, so what carries the
/// body feels `τ = c − s K x`: `K` is the skew part beside the symmetric one, of size `κ`, and `s` how stiffly the body is carried, 1
/// in heavy bearings and 0 in gimbals of no weight. Taken as it comes, `x = τ`, it swings ever wider past `κ = 1`. Moved by `B (τ − x)` it
/// draws in at `|1 − B (1 + s K)|` a step, and `B = (a + ½ K)⁻¹`, `a = ½ (1 + √(1 + κ²))`, makes the worst of all `s` least: 0.45 at
/// `κ = 1`, 0.74 at 4, and under one always.
fn follows(k: &DMat3, size: f64) -> DMat3 {
    let a = 0.5 * (1.0 + kn_math::det::sqrt(1.0 + size * size));
    (DMat3::from_diagonal(DVec3::splat(a)) + *k * 0.5).inverse()
}

/// Whether the symmetric part of `a` is positive definite, by Sylvester's criterion. A wheel's gyroscopic slope is skew and leaves
/// `A` as firm as its inertia; a thin rod's that tumbles end over end is not, and past half its inertia it is no mass any more.
fn firm(a: &DMat3) -> bool {
    let even = (*a + a.transpose()) * 0.5;
    let (x, y) = (even.x_axis, even.y_axis);
    x.x > 0.0 && x.x * y.y > x.y * x.y && even.determinant() > 0.0
}

/// `½ h ν`: how much of it the skew part is beside the symmetric one. A skew matrix of size `κ` has two entries of it.
fn beside(inertia: &DMat3, odd: &DMat3) -> f64 {
    let m = *inertia * *odd;
    let size: f64 = [m.x_axis, m.y_axis, m.z_axis].iter().map(|c| c.length_squared()).sum();
    kn_math::det::sqrt(0.5 * size)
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

/// The angular velocity after the gyroscopic term `G` over `h`, implicitly: one Newton step on `I (ω − ω₀) + h G(ω) = 0`
/// (Catto, "Numerical Methods", GDC 2015). `inertia` is the body's in the world's axes, where it is known.
pub(super) fn damped((b, axle): (&Body, Option<DVec3>), inertia: Option<DMat3>, h: f64) -> DVec3 {
    let calm = calm(b.w, h);
    let axle = axle.filter(|_| !calm);
    if plain((b, axle), &(b.inertia + b.extra_inertia)) {
        return b.w;
    }
    let inertia = inertia.unwrap_or_else(|| b.world_inertia());
    let (torque, a) = if calm {
        (b.w.cross(inertia * b.w), inertia)
    } else {
        let (torque, slope) = gyroscopic((b, &inertia), axle);
        (torque, inertia + slope * h)
    };
    if a.determinant().abs() > 0.0 { b.w - a.inverse() * (torque * h) } else { b.w }
}
