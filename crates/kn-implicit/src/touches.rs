//! Reading each contact point on a body with what an impact rule needs beside its force: its normal, the group it
//! touches, that group's mass at the point and the speed they closed at as the last tick began (the energy-equivalent
//! impact load, #59).

use kn_math::DVec3;

use crate::body::Body;
use crate::solver::{ReactionIndex, Solver};

/// One contact point's push on a body, world frame ([`Solver::indexed_touches`]).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Touch {
    /// Where it acts, on the body (m).
    pub at: DVec3,
    /// The contact's normal, unit, pointing into the body.
    pub normal: DVec3,
    /// Its force on the body (N), its impulse over the tick, as [`Solver::indexed_loads`] reads it.
    pub force: DVec3,
    /// The group it touches; `None` for a fixed surface.
    pub other: Option<usize>,
    /// The other group's mass at the point along the normal (kg), `1 / (1/m + (r × n)ᵀ I⁻¹ (r × n))` (Featherstone,
    /// *Rigid Body Dynamics Algorithms*, 2008, §11.3): infinite for a fixed body.
    pub other_mass: f64,
    /// How fast the other side closed on the body at the point along the normal as the last tick began (m/s).
    pub closing: f64,
}

impl Solver {
    /// Each contact point on model body `body` in the last tick, into `out` (cleared first), in the order and with the
    /// points [`Solver::indexed_loads`] gives after its joints'.
    pub fn indexed_touches(&self, index: &ReactionIndex, body: usize, out: &mut Vec<Touch>) {
        out.clear();
        let Some(m) = self.members.get(body) else { return };
        let g = m.group;
        let h = self.settings.step;
        let Some(own) = self.bodies.get(g) else { return };
        if h <= 0.0 {
            return;
        }
        let was = |b: &Body, at: DVec3| b.prev_v + b.prev_w.cross(at - b.x);
        for &ci in index.ground.get(g).into_iter().flatten() {
            let Some(c) = self.contacts.get(ci) else { continue };
            let force = DVec3::new(c.impulse[1], c.impulse[0], c.impulse[2]) / h;
            if force != DVec3::ZERO {
                let closing = -was(own, c.point).dot(DVec3::Y);
                out.push(Touch {
                    at: c.point,
                    normal: DVec3::Y,
                    force,
                    other: None,
                    other_mass: f64::INFINITY,
                    closing,
                });
            }
        }
        for &pi in index.pairs.get(g).into_iter().flatten() {
            let Some(p) = self.pairs.contacts.get(pi) else { continue };
            let f_on_b = (p.normal * p.impulse[0] + p.t1 * p.impulse[1] + p.t2 * p.impulse[2]) / h;
            if f_on_b == DVec3::ZERO {
                continue;
            }
            let (at, normal, force, other) = if p.body_b == g {
                (p.point_b, p.normal, f_on_b, p.body_a)
            } else {
                (p.point_a, -p.normal, -f_on_b, p.body_b)
            };
            let other = self.bodies.get(other).filter(|b| !b.fixed).map(|b| (other, b));
            let (other_mass, theirs) =
                other.map_or((f64::INFINITY, DVec3::ZERO), |(_, b)| (mass_at(b, at, normal), was(b, at)));
            let closing = (theirs - was(own, at)).dot(normal);
            out.push(Touch { at, normal, force, other: other.map(|(i, _)| i), other_mass, closing });
        }
    }
}

/// Group `b`'s mass at `at` along `n`.
fn mass_at(b: &Body, at: DVec3, n: DVec3) -> f64 {
    if b.mass <= 0.0 {
        return f64::INFINITY;
    }
    let turn = b.q.conjugate() * (at - b.x).cross(n);
    let det = b.inertia.determinant();
    let spin = if det > 0.0 { turn.dot(b.inertia.inverse() * turn) } else { 0.0 };
    1.0 / (1.0 / b.mass + spin)
}
