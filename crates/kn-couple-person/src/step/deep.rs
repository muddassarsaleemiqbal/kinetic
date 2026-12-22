//! The long step out of a deep lean (PER-02 (e); `docs/decisions.md` §583).
//!
//! Past about 13° of lean the body falls, while the foot is in the air, as far as the front knee can take it, and three
//! things decide whether the step holds:
//!
//! - **The trunk rides with the falling body.** Turned upright over the stance hip as the leg swings, the trunk and the
//!   leg both ask the ground for a push forward, more than friction gives under a leg already 40° from upright: the
//!   stance foot slid back and the body dropped freely, 0.18 m by touchdown at a 30° lean. Riding, it drops 0.05 m.
//! - **The foot comes down at once**, as soon as it nears its place, in [`LOWERING`] rather than a quiet step's time.
//! - **The landing is a lunge** ([`crate::lunge`], [`Kind::Catch`]): the body is carried over the front foot with that
//!   knee deep, and up. Past [`DEEPEST`] the body lands lower and faster, and the numbers are others
//!   ([`Kind::CatchFar`]).

use kn_math::{DQuat, DVec3, det};
use kn_person_body::Joint;
use kn_physics::World;

use crate::lunge::Kind;
use crate::rig::Person;

/// The centre of mass's lean over the stance ankle past which a capture step ahead is a deep one, rad: 13° (estimate,
/// `docs/decisions.md` §583).
const DEEP: f64 = 0.227;
/// The same past which it is one of the deepest, rad: 26° (estimate, §583).
const DEEPEST: f64 = 0.46;
/// How near its place along the heading the foot comes before it is lowered, m (estimate, §583).
pub(super) const NEAR: f64 = 0.05;
/// How long it takes to come down, s (estimate, §583).
pub(super) const LOWERING: f64 = 0.04;

/// How far short of the capture point a deep step lands, m (searched, §583).
pub(super) fn short(kind: Kind) -> f64 {
    if kind == Kind::CatchFar { 0.0332 } else { 0.0616 }
}

/// How far the trunk is let ride with the falling body, over its lean (searched, §583): past 1 the hip pitches it a
/// little further.
fn rides(kind: Kind) -> f64 {
    if kind == Kind::CatchFar { 1.11 } else { 1.07 }
}

impl Person {
    /// The lunge a capture step lifting now off the other foot, its ankle at `st`, will land as: none unless the centre of
    /// mass is past [`DEEP`] ahead of the ankle, in no walk.
    pub(super) fn leans_deep(&self, world: &World, st: DVec3, heading: DVec3) -> Option<Kind> {
        let c = self.centre_of_mass(world).0 - st;
        let lean = det::atan2(c.dot(heading), c.y);
        (self.walk.is_none() && lean > DEEP).then_some(if lean > DEEPEST { Kind::CatchFar } else { Kind::Catch })
    }

    /// The stance hip's offset that lets the trunk ride with the falling body: the pelvis held at [`rides`] of its own
    /// tilt from upright.
    pub(super) fn pelvis_riding(&self, world: &World, hip: Joint, kind: Kind) -> Option<DQuat> {
        let pelvis = world.pose(self.body(hip.parent())?)?.rotation;
        let tilt = DQuat::IDENTITY.slerp(pelvis * self.upright.inverse(), rides(kind));
        self.pelvis_held(world, hip, tilt * self.upright)
    }
}
