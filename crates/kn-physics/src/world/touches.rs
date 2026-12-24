//! Reading each contact point on a body with what an impact rule needs beside its force: the point's normal, the body
//! it touches and that body's mass at the point (`kn-structure`'s energy-equivalent impact load, #59). An impact's
//! closing speed is the touching bodies' relative velocity at the point along the normal at the start of the step, so a
//! caller reads their velocities ([`World::velocity`]) before stepping.

use kn_body::Place;
use kn_math::DVec3;

use super::{BodyId, World};

/// One contact point's push on a body, world frame ([`World::touches`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Touch {
    /// Where it acts, on the body.
    pub at: DVec3,
    /// The contact's normal, unit, pointing into the body.
    pub normal: DVec3,
    /// Its force on the body, push and friction (N): its impulse over the step, as [`World::body_loads`] reads it.
    pub force: DVec3,
    /// The body it touches.
    pub other: BodyId,
    /// The other body's mass at the point along the normal (kg), `1 / (1/m + (r × n)ᵀ I⁻¹ (r × n))` of its own link
    /// alone (Featherstone, *Rigid Body Dynamics Algorithms*, 2008, §11.3, a free body's apparent mass): infinite for a
    /// fixed body.
    pub other_mass: f64,
}

impl World {
    /// Each contact point on `body` this step, into `out` (cleared first): the contact part of [`World::body_loads`],
    /// in the same order, with each point's normal and the body it touches.
    pub fn touches(&self, body: BodyId, out: &mut Vec<Touch>) {
        let bi = self.at(body);
        out.clear();
        let h = self.impulse_step;
        if h <= 0.0 {
            return;
        }
        self.each_pair_of(bi, |k| {
            let Some(pair) = self.contacts.pairs().get(k) else { return };
            let (sign, own, other) = match (pair.a == bi, pair.b == bi) {
                (_, true) => (1.0, pair.b, pair.a),
                (true, false) => (-1.0, pair.a, pair.b),
                _ => return,
            };
            let pose = self.pose_of(own);
            for p in self.contacts.points_of(pair) {
                let local = if sign > 0.0 { p.local_b } else { p.local_a };
                let at = pose.transform_point(local);
                let normal = p.normal * sign;
                out.push(Touch {
                    at,
                    normal,
                    force: (p.normal * p.lambda_n + p.friction()) * (sign / h),
                    other: self.body_id(other),
                    other_mass: self.mass_at(other, at, normal),
                });
            }
        });
    }

    /// Body `b`'s own link's mass at `at` along `n`; infinite for a fixed or removed body.
    fn mass_at(&self, b: usize, at: DVec3, n: DVec3) -> f64 {
        let Some(Place::Link { tree, link }) = self.bodies.get(b).map(|body| body.place) else { return f64::INFINITY };
        let Some(l) = self.trees.get(tree).and_then(|t| t.links.get(link)) else { return f64::INFINITY };
        if l.mass <= 0.0 {
            return f64::INFINITY;
        }
        let turn = l.pose.rotation.conjugate() * (at - l.pose.position).cross(n);
        let spin = |a: f64, i: f64| if i > 0.0 { a * a / i } else { 0.0 };
        let give = 1.0 / l.mass + spin(turn.x, l.inertia.x) + spin(turn.y, l.inertia.y) + spin(turn.z, l.inertia.z);
        1.0 / give
    }
}
