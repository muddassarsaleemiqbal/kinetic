//! The world's external rows as the machine solver takes them: each kind as a line `J v + soft λ = target` between
//! bounds ([`kn_implicit::Law`]).
//!
//! - **Compliant**, `F = −k x − c u` on the position `x` half way through the step: `soft = 1 / h (h k / 2 + c)`, `target =
//!   −k x₀ / (h k / 2 + c)`. The solver moves places by the rates it ends with, and a spring read half way loses `ω h / 4` of
//!   critical a radian, what the world's own rows lose (`kn-constraint`, `external.rs`), and is stable at any step: the
//!   recurrence's determinant is `1 / (1 + ω² h² / 2)`.
//! - **Compliant, its force a mean over the step** (`World::average_external_row`), `F = −k (x₀ + h (u₁ − u₀) / 4) − c u₁`:
//!   places move by the rates a step ends with, so those rates stand half a step before the places, and there Newmark's average
//!   acceleration, the trapezoid's rule, reads `x₁ − 2 x₀ + x₋₁ = −(h ω)² (x₁ + 2 x₀ + x₋₁) / 4`. It takes nothing from a swing at
//!   any step.
//! - **Series**, a carcass in series with a tread, by backward Euler as `kn-constraint`'s `series.rs` has it: `soft = 1 / h (h k +
//!   c) + tread / h`, `target = drift − k u₀ / (h k + c)`.
//! - **Unilateral**: `J v ≥ −gap / h`, and an overlap taken out as the solver takes out a stop's (SPOOK).
//! - **Crush**: held at no more than its cap while the stroke lasts, rigid at its end.
//! - **Bounded**, **OneWay**, **Resist**: a rate, and its bounds.

use kn_articulation::{ExternalEntry, ExternalKind, ExternalSide, JointPlace};
use kn_implicit::{External, Given, Grip, Law, Side, Solver};
use kn_math::det;
use rayon::prelude::*;

use super::Seats;
use crate::world::World;

/// How fast the solver takes out an overlap, a share a step, and what it keeps of the rate it came in at (`kn-implicit`,
/// `rows.rs`, `Spook` at its relaxation of two steps).
const OUT: f64 = 4.0 / 9.0;
const KEPT: f64 = 1.0 / 9.0;
/// The fewest rows a thread takes at a time, some 50 µs of work: a machine of fewer than twice as many keeps to one.
const ROWS: usize = 128;

/// Whether the solver takes this row's kind.
pub(super) fn taken(e: &ExternalEntry) -> bool {
    e.line.is_none()
}

impl World {
    /// The rows `own` and the pairs `touches` of a machine for the coming step, put to its solver, in the storage `rows`.
    pub(super) fn lend_rows(
        &self,
        solver: &mut Solver,
        (own, touches): (&[usize], &[usize]),
        seats: &Seats,
        rows: &mut Vec<External>,
    ) {
        let h = solver.step_length();
        rows.clear();
        let at = |i: usize| seats.row.get(i).copied().flatten().map_or(0, |r| r.1);
        let lent = |e: &ExternalEntry| {
            let mut sides = [None; 3];
            for (lent, side) in sides.iter_mut().zip(&e.sides) {
                *lent = side.as_ref().and_then(|side| self.lent_side(seats, side));
            }
            External { sides, law: self.law_on(e, h, at), partner: e.partner.map(at), was: was(e, h) }
        };
        // One place in the list for each of `own`: a row's partner and its normal are named by theirs.
        let each = own.par_iter().with_min_len(ROWS);
        rows.par_extend(each.map(|&i| self.externals.get(i).map_or_else(External::default, lent)));
        self.lend_touches(touches, seats, h, rows);
        solver.set_externals(rows);
    }

    /// The row `e`'s law, its friction under the row `at` which its normal row is on its machine.
    pub(super) fn law_on(&self, e: &ExternalEntry, h: f64, at: impl Fn(usize) -> usize) -> Law {
        let law = law(e, h, if e.mean { self.rate_now(e) } else { 0.0 });
        Law { grip: law.grip.map(|g| Grip { normal: at(g.normal), ..g }), ..law }
    }

    /// How fast the row `e`'s bodies and joints move along it as they stand.
    fn rate_now(&self, e: &ExternalEntry) -> f64 {
        let link = |tree: usize, link: usize| self.trees.get(tree).and_then(|t| t.links.get(link));
        let rate = |side: &ExternalSide| match *side {
            ExternalSide::Body { body, force, local, moment } => {
                let (v, w) = self.velocity_of(body);
                let lever = self.pose_of(body).rotation * local;
                v.dot(force) + w.dot(lever.cross(force) + moment)
            }
            ExternalSide::Dof { joint, j } => match self.joints.get(joint).map(|j| j.place) {
                Some(JointPlace::Tree { tree, link: l }) => link(tree, l).map_or(0.0, |l| l.qd.dot(j)),
                _ => 0.0,
            },
        };
        e.sides.iter().flatten().map(rate).sum()
    }

    /// A side of a row on the working copy; `None` for one that stands still or is gone.
    fn lent_side(&self, seats: &Seats, side: &ExternalSide) -> Option<Side> {
        match *side {
            ExternalSide::Body { body, force, local, moment } => {
                let seat = seats.seat(body)?;
                // From the model body's centre, the composite's where it is welded into one.
                let turn = self.pose_of(body).rotation * seat.on.rotation.inverse();
                let lever = turn * seat.on.transform_point(local);
                Some(Side::Body { body: seat.body, force, moment: lever.cross(force) + moment })
            }
            ExternalSide::Dof { joint, j } => {
                let joint = seats.joint(joint)?.1;
                Some(Side::Joint { joint, effort: j })
            }
        }
    }
}

/// The row `e`'s law over a step of `h`, its bodies moving along it at `came` as the step begins where its force is a mean.
fn law(e: &ExternalEntry, h: f64, came: f64) -> Law {
    let grip = e.coulomb.map(|c| Grip { normal: c.normal, mu: c.mu, hold: h * c.cohesion });
    let within = |most: f64| Law { least: -most, most, grip, ..Law::default() };
    let pushing = |target: f64, most: f64| Law { target, least: 0.0, most, ..Law::default() };
    // Closing `c` at most to nothing.
    let closing = |c: f64, most: f64| {
        let target = if c > 0.0 { -c / h } else { KEPT * e.rate - OUT * c / h };
        pushing(target, most)
    };
    match e.kind {
        ExternalKind::Bounded { cap, slope, rate } => {
            Law { target: rate, slope: h * slope, ..within(h * det::max(cap, 0.0)) }
        }
        ExternalKind::OneWay { rate } => pushing(rate, f64::INFINITY),
        ExternalKind::Resist { cap, rate } => pushing(rate, h * det::max(cap, 0.0)),
        ExternalKind::Unilateral { gap } => closing(gap + e.moved, f64::INFINITY),
        ExternalKind::Compliant { stiffness, damping, position, least, most } => {
            let (part, was) = if e.mean { (0.25 * h * stiffness, came) } else { (0.5 * h * stiffness, 0.0) };
            let s = part + damping;
            if s <= 0.0 {
                return Law::default();
            }
            Law {
                soft: 1.0 / (h * s),
                target: (part * was - stiffness * (position + e.moved)) / s,
                drag: h * damping,
                least: h * least,
                most: h * most,
                ..Law::default()
            }
        }
        ExternalKind::Crush { gap, cap, stroke } => {
            let left = gap + e.moved + stroke;
            if left + h * e.rate <= 0.0 {
                return closing(left, f64::INFINITY);
            }
            pushing(-det::max(gap + e.moved, 0.0) / h, h * det::max(cap, 0.0))
        }
        ExternalKind::Series { stiffness, damping, deflection, tread, drift, cap } => {
            let s = h * stiffness + damping;
            let (soft, back) = if s > 0.0 { (1.0 / (h * s), stiffness * deflection / s) } else { (0.0, 0.0) };
            Law { soft: soft + det::max(tread, 0.0) / h, target: drift - back, ..within(h * det::max(cap, 0.0)) }
        }
    }
}

/// How the row `e` stood as its last step ended, its impulse as over a step of `h`.
pub(super) fn was(e: &ExternalEntry, h: f64) -> Given {
    Given {
        impulse: if e.lambda_step > 0.0 { e.lambda * h / e.lambda_step } else { 0.0 },
        rate: e.rate,
        bound: e.saturated,
    }
}

/// Keeps in the row `e` what the solver gave it over a step of `h`.
pub(super) fn keep(e: &mut ExternalEntry, given: Given, h: f64) {
    (e.lambda, e.lambda_step, e.load) = (given.impulse, h, given.impulse / h);
    (e.rate, e.saturated, e.let_go) = (given.rate, given.bound, 0.0);
    e.moved += h * given.rate;
    if let ExternalKind::Series { stiffness, damping, deflection, tread, drift, .. } = &mut e.kind {
        let s = h * *stiffness + *damping;
        // While its tread holds, its carcass goes with the rim; once it slides, by its force alone (`series.rs`).
        *deflection = if s <= 0.0 {
            0.0
        } else if given.bound {
            (*damping * *deflection - given.impulse) / s
        } else {
            *deflection + h * (given.rate - *drift) + det::max(*tread, 0.0) * given.impulse
        };
    }
}
