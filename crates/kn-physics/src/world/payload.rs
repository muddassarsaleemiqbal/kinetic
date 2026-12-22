//! What a body carries (`docs/design/consistency.md` §2, `set_body_payload`): a bucket's soil, a tank's fuel, a hull's
//! floodwater, a carried load or ice. It rides its body rigidly, at its own centre of mass with its own inertia, so
//! the body's own mass (`set_mass`) is left alone and a payload that changes every step re-splits nothing.
//!
//! A body that carries something rides a link of its own (`world/composite.rs`): the link's frame is the body and its
//! load's centre of mass and principal axes combined, the body's pose its own, and the load's inertia in the welds'
//! loads with the body's (`kn_articulation::Load`).
//!
//! Mass that comes or goes at a velocity of its own exchanges momentum with the body: soil scooped from the ground at
//! rest, fuel pumped in from a hose. Over a change of `Δm` entering (or leaving, `Δm < 0`) at velocity `v_in` where the
//! body's point moves at `v`, the body and its contents take the impulse `Δm (v_in − v)` there: the momentum balance of
//! a variable-mass body (Meriam and Kraige, *Engineering Mechanics: Dynamics*, section 4/7, "variable mass"; Thomson,
//! *Introduction to Space Dynamics*, Wiley 1961, section 8.1). Mass that comes at the body's own velocity exchanges
//! none, and the body's velocity is kept through the change; without the exchange, momentum and energy would be made
//! (`air-water.md` §2.2).

use kn_articulation::Load;
use kn_body::Place;
use kn_math::{DMat3, DVec3};
use kn_units::Kilograms;

use super::{BodyId, World};

/// What a body carries.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Payload {
    /// Its mass; zero for nothing.
    pub mass: Kilograms,
    /// Its centre of mass in the body's frame, metres from the body's own centre of mass along its axes.
    pub centre: DVec3,
    /// Its inertia about its own centre of mass, along the body's axes, kg·m²: symmetric and positive semidefinite.
    pub inertia: DMat3,
}

impl Payload {
    /// Nothing carried.
    pub const NONE: Self = Self { mass: Kilograms::new(0.0), centre: DVec3::ZERO, inertia: DMat3::ZERO };

    /// A point mass `mass` at `centre` in the body's frame.
    #[must_use]
    pub const fn point(mass: Kilograms, centre: DVec3) -> Self {
        Self { mass, centre, inertia: DMat3::ZERO }
    }

    /// Whether it is a real load: finite, a mass of zero or more, and an inertia symmetric (to rounding) and positive
    /// semidefinite.
    pub(super) fn is_valid(&self) -> bool {
        let m = self.inertia;
        let cols = [m.x_axis, m.y_axis, m.z_axis];
        if !(self.mass.value().is_finite() && self.mass.value() >= 0.0 && self.centre.is_finite())
            || cols.iter().any(|c| !c.is_finite())
        {
            return false;
        }
        let scale = kn_math::det::max(m.x_axis.x.abs() + m.y_axis.y.abs() + m.z_axis.z.abs(), f64::MIN_POSITIVE);
        let skew = (m - m.transpose()).to_cols_array().iter().fold(0.0, |a: f64, x| kn_math::det::max(a, x.abs()));
        let (principal, _) = kn_math::symmetric_eigen(m);
        skew <= 1e-12 * scale && principal.min_element() >= -1e-12 * scale
    }
}

impl World {
    /// What `body` carries (`Payload::NONE` for nothing), entering or leaving at the world velocity `entry`: mass that
    /// comes at another velocity than the body's own at the load's centre takes or gives momentum (see the module).
    /// The body's own mass is unchanged, and so is its pose. Returns `false`, changing nothing, for a body that does
    /// not move (static, removed, never made) or a payload that is not finite, has a negative mass or an inertia that
    /// is not symmetric and positive semidefinite; that refusal is counted ([`World::refused`]).
    pub fn set_body_payload(&mut self, body: BodyId, payload: Payload, entry: DVec3) -> bool {
        let bi = self.at(body);
        let moving = self.bodies.get(bi).is_some_and(|b| matches!(b.place, Place::Link { .. }));
        let (Some(pose), Some((v, w))) = (self.pose(body), self.velocity(body)) else { return false };
        if !moving || !payload.is_valid() || !entry.is_finite() {
            self.refused += 1;
            return false;
        }
        let before = self.payloads.get(&bi).copied();
        let gained = payload.mass.value() - before.map_or(0.0, |p| p.mass);
        // Where the mass comes or goes: the new load's centre, or the old one's when it all leaves.
        let centre = if payload.mass.value() > 0.0 { payload.centre } else { before.map_or(DVec3::ZERO, |p| p.centre) };
        let at = pose.transform_point(centre);
        let moving_at = v + w.cross(at - pose.position);
        if payload.mass.value() > 0.0 {
            let load = Load { mass: payload.mass.value(), centre: payload.centre, inertia: payload.inertia };
            self.payloads.insert(bi, load);
        } else {
            self.payloads.remove(&bi);
        }
        self.explode_of(bi);
        self.edits += 1;
        self.active.mass_edits += 1;
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        if let Some(t) = self.tree_of(bi).and_then(|t| self.trees.get_mut(t)) {
            t.asleep = false;
            t.still_time = 0.0;
            t.poked = true;
        }
        let impulse = (entry - moving_at) * gained;
        let h = self.settings.step.value();
        if impulse != DVec3::ZERO && h > 0.0 {
            // Over the coming step: an impulse `J` as the force `J / h` for one step.
            self.apply_force(body, impulse / h, at);
        }
        true
    }

    /// What `body` carries, if anything.
    #[must_use]
    pub fn body_payload(&self, body: BodyId) -> Option<Payload> {
        let bi = self.at(body);
        self.payloads.get(&bi).map(|p| Payload { mass: Kilograms::new(p.mass), centre: p.centre, inertia: p.inertia })
    }
}
