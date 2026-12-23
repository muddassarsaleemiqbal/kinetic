//! The support under the feet as it moves (§2.2): its velocity, which the capture point is taken against, and the
//! part of its acceleration that has persisted, fed forward through `kn-person-balance`'s gate.
//!
//! Each step the body the feet stand on is read (the one its contacts press hardest); its velocity under the ankles,
//! `v + ω × r`, is the frame the capture point is measured in, and its change over the step, the acceleration the
//! gate passes once it has lasted 40 ms, low-passed at 4 Hz (`docs/decisions.md` §342). A foot that changes body, or
//! no foot down, starts the difference again. On a fixed floor everything is zero and the law is §345's.

use kn_math::DVec3;
use kn_person_balance::platform::Gate;
use kn_person_body::Segment;
use kn_physics::{BodyId, World};
use kn_units::Seconds;

use crate::rig::Person;

/// The support's motion as the person last read it.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Support {
    /// The body under the feet and its velocity under the ankles last step.
    last: Option<(BodyId, DVec3)>,
    /// The velocity under the ankles, world.
    pub(crate) velocity: DVec3,
    /// The acceleration fed forward, horizontal, world.
    pub(crate) feed: DVec3,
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
}

impl Person {
    /// Reads the support under the feet for this step of the world: its velocity under the ankles, and the gated
    /// feed-forward of its acceleration.
    pub(crate) fn read_support(&mut self, world: &World) {
        let dt = world.settings().step;
        let under = [Segment::FootLeft, Segment::FootRight].iter().find_map(|f| self.ground_under(world, *f));
        let at = self.ankles(world).unwrap_or(DVec3::ZERO);
        let now = under.and_then(|b| {
            let (v, w) = world.velocity(b)?;
            let p = world.pose(b)?.position;
            Some((b, v + w.cross(at - p)))
        });
        let accel = match (self.support.last, now) {
            (Some((a, v0)), Some((b, v1))) if a == b && dt.value() > 0.0 => (v1 - v0) / dt.value(),
            _ => DVec3::ZERO,
        };
        let flat = DVec3::new(accel.x, 0.0, accel.z);
        let drag = core::mem::take(&mut self.support.drag);
        self.support.feed = self.support.gate.push(world.steps(), flat, Seconds::new(dt.value())) + drag;
        self.support.velocity = now.map_or(DVec3::ZERO, |(_, v)| v);
        self.support.last = now;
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
