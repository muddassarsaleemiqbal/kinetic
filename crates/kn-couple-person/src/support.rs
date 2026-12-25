//! The support under the feet as it moves (§2.2): its velocity, which the capture point is taken against, and the
//! part of its acceleration that has persisted, fed forward through `kn-person-balance`'s gate.
//!
//! Each step the body the feet stand on is read (the one its contacts press hardest); its velocity under the ankles,
//! `v + ω × r`, is the frame the capture point is measured in, and its change over the step, the acceleration the
//! gate passes once it has lasted 40 ms, low-passed at 4 Hz (`docs/decisions.md` §342). A foot that changes body, or
//! no foot down for longer than a hop, starts the difference again. On a fixed floor everything is zero and the law is §345's.

use kn_math::DVec3;
use kn_person_balance::platform::Gate;
use kn_person_body::Segment;
use kn_physics::{BodyId, World};
use kn_units::Seconds;

use crate::rig::Person;

/// How long the support is taken to go on as it did once no foot bears on it, s: a two-footed hop's flight, 0.1 s at
/// the longest seen (estimate, §1509).
const REMEMBERS: f64 = 0.15;
/// The acceleration fed forward from which the support pulls, m/s² (tried at 0.1, 0.2 and 0.4 with the same falls, §1507).
const PULLS: f64 = 0.2;

/// The support's motion as the person last read it.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Support {
    /// The body under the feet and its velocity under the ankles last step.
    last: Option<(BodyId, DVec3)>,
    /// The velocity under the ankles, world.
    pub(crate) velocity: DVec3,
    /// The acceleration fed forward, horizontal, world.
    pub(crate) feed: DVec3,
    /// The share of it that is the support's own, no wind's and no drag's.
    #[serde(default)]
    pub(crate) own: DVec3,
    /// The feed-forward's lean along the heading last step, `a_ff / ω²`, m.
    pub(crate) shift: f64,
    /// The same across the heading, m.
    pub(crate) shift_across: f64,
    /// How far across the legs' lean carries the centre of mass, m (§376).
    pub(crate) lean: f64,
    /// What the ground's drag on the walk asks of the body's lean, as an acceleration of the support would, world
    /// ([`crate::Person::drag_underfoot`]): fed once, by the next step's reading.
    pub(crate) drag: DVec3,
    /// The wind it leans into ([`crate::wind`]).
    #[serde(default)]
    pub(crate) braced: crate::wind::Braced,
    gate: Gate,
    /// Whether the support itself, and no wind or drag, pulls by more than [`PULLS`].
    #[serde(default)]
    pulling: bool,
    /// Its acceleration as last read, horizontal, world.
    #[serde(default)]
    pulls: DVec3,
    /// How long no foot has borne on it, s.
    #[serde(default)]
    off: f64,
    /// The world's step up to which what they have laid out has gone along with it ([`crate::along`]).
    #[serde(default)]
    pub(crate) along: Option<u64>,
}

impl Support {
    /// Forgets how it moved before a while in which nobody read it, so that no jolt is made of the difference.
    pub(crate) const fn starts_again(&mut self) {
        self.last = None;
    }

    /// The body last stood on and its velocity `dt` later, while no foot has borne on it for less than
    /// [`REMEMBERS`]: it goes on as it did (`docs/decisions.md` §1509).
    pub(crate) fn carries_on(&self, dt: f64) -> Option<(BodyId, DVec3)> {
        let (body, v) = self.last?;
        (self.off < REMEMBERS).then(|| (body, v + self.pulls * dt))
    }
}

impl Person {
    /// Reads the support under the feet for this step of the world: its velocity under the ankles, and the gated
    /// feed-forward of its acceleration.
    pub(crate) fn read_support(&mut self, world: &World) {
        self.goes_along(world);
        let dt = world.settings().step;
        let now = self.under_the_ankles(world).map(|(b, v, _)| (b, v));
        self.support.off = if now.is_some() { 0.0 } else { self.support.off + dt.value() };
        let now = now.or_else(|| self.support.carries_on(dt.value()));
        let accel = match (self.support.last, now) {
            (Some((a, v0)), Some((b, v1))) if a == b && dt.value() > 0.0 => (v1 - v0) / dt.value(),
            _ => DVec3::ZERO,
        };
        let flat = DVec3::new(accel.x, 0.0, accel.z);
        self.support.pulls = flat;
        let drag = core::mem::take(&mut self.support.drag);
        let gated = self.support.gate.push(world.steps(), flat, Seconds::new(dt.value()));
        self.support.pulling = gated.length() > PULLS;
        self.support.own = gated;
        self.support.feed = gated + drag;
        self.support.velocity = now.map_or(DVec3::ZERO, |(_, v)| v);
        self.support.last = now;
    }

    /// Whether the support pulls away under them, on ground that grips.
    pub(crate) fn is_pulled(&self) -> bool {
        self.support.pulling && !self.on_ice()
    }

    /// The body under the feet, its velocity under the ankles and its rate of turn.
    pub(crate) fn under_the_ankles(&self, world: &World) -> Option<(BodyId, DVec3, DVec3)> {
        let b = [Segment::FootLeft, Segment::FootRight].iter().find_map(|f| self.stands_upon(world, *f))?;
        let at = self.ankles(world).unwrap_or(DVec3::ZERO);
        let (v, w) = world.velocity(b)?;
        Some((b, v + w.cross(at - world.pose(b)?.position), w))
    }

    /// The velocity of what they lie, kneel or stand on, under their ankles; none in the air, or in water.
    pub(crate) fn borne_along(&self, world: &World) -> DVec3 {
        let at = self.ankles(world).unwrap_or(DVec3::ZERO);
        let on = self.bearing(world).and_then(|b| Some((world.pose(b)?.position, world.velocity(b)?)));
        on.map_or(DVec3::ZERO, |(p, (v, w))| v + w.cross(at - p))
    }

    /// The support's velocity under the ankles, as last read.
    #[must_use]
    pub fn support_velocity(&self) -> DVec3 {
        self.support.velocity
    }

    /// The support's acceleration fed forward, as last read.
    #[must_use]
    pub fn support_feed(&self) -> DVec3 {
        self.support.feed
    }
}
