//! What each foot stands on, or stood on till just now (`docs/decisions.md` §1501).
//!
//! A foot that carries the body rocks and shifts, and for a step now and then no contact of its sole bears. Taken at its word, the ankle's
//! balance torque lets go of the ground, the support's velocity reads zero, and a leg that carries is swung back down onto the
//! ground it has not left: the body is dropped and caught again. So a foot stands on its ground until its ankle has risen a millimetre
//! off where it last bore. On ice, where a foot that stands slides, and in water, which lifts it, only what bears counts.

use kn_math::DVec3;
use kn_person_body::Segment;
use kn_physics::{BodyId, World};

use crate::leg::Leg;
use crate::rig::Person;
use crate::step::Gait;

/// How far a foot rises off its ground, sinks into it and shifts over it and still stands on it, m (tried, §1501: at 2 mm more of the
/// falls got up from fail).
const RISES: f64 = 1e-3;
const SINKS: f64 = 3e-3;
const SHIFTS: f64 = 0.02;
/// How slowly the body moves over what it stands on for one who stands still, m/s (tried, §1266).
const STILL: f64 = 0.05;

/// Where a foot last bore on a body, in the body's frame.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Stood {
    ground: BodyId,
    /// The ankle.
    ankle: DVec3,
    /// The way the ground pushed.
    normal: DVec3,
}

impl Person {
    /// The body a foot stands on: the one it bears on, or else the one it bore on till just now.
    pub(crate) fn stands_upon(&self, world: &World, foot: Segment) -> Option<BodyId> {
        self.ground_under(world, foot).or_else(|| self.barely_off(world, foot))
    }

    /// The body `foot` last bore on, while it is as good as on it.
    fn barely_off(&self, world: &World, foot: Segment) -> Option<BodyId> {
        let side = usize::from(foot == Segment::FootRight);
        let stood = self.stood.get(side).copied().flatten().filter(|_| foot.is_foot())?;
        if self.on_ice() || self.is_buoyed(world) {
            return None;
        }
        let on = world.pose(stood.ground)?;
        let off = self.ankle(world, Leg::of(side).ankle)? - on.transform_point(stood.ankle);
        let up = on.rotation * stood.normal;
        let rise = off.dot(up);
        (-SINKS < rise && rise < RISES && (off - up * rise).length() < SHIFTS).then_some(stood.ground)
    }

    /// Marks where each foot bears now, and how long they have stood still.
    pub(crate) fn mark_stood(&mut self, world: &World) {
        let mut touches = Vec::new();
        for side in [0, 1] {
            let leg = Leg::of(side);
            let (Some(body), Some(ankle)) = (self.body(leg.foot), self.ankle(world, leg.ankle)) else { continue };
            world.touches(body, &mut touches);
            let hardest = touches
                .iter()
                .filter(|t| !self.bodies.contains(&t.other) && t.force.dot(t.normal) > 0.0)
                .max_by(|a, b| a.force.dot(a.normal).total_cmp(&b.force.dot(b.normal)));
            let Some((t, on)) = hardest.and_then(|t| Some((t, world.pose(t.other)?))) else { continue };
            let stood = Stood {
                ground: t.other,
                ankle: on.inverse().transform_point(ankle),
                normal: on.rotation.inverse() * t.normal,
            };
            if let Some(slot) = self.stood.get_mut(side) {
                *slot = Some(stood);
            }
        }
        let on_both = [Segment::FootLeft, Segment::FootRight].iter().all(|f| self.ground_under(world, *f).is_some());
        let slow = (self.centre_of_mass(world).1 - self.support.velocity).length() < STILL;
        let stands = self.gait == Gait::Standing && self.walk.is_none() && on_both && slow;
        self.still_for = if stands { self.still_for + world.settings().step.value() } else { 0.0 };
    }
}
