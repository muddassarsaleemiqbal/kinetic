//! The end of a double support whose rear foot has left the ground (`docs/decisions.md` §1219).
//!
//! Up a slope the hips rise and go on over the front foot until the rear leg no longer reaches the ground, long before a slow walk's double
//! support is over. From then on the body stands on the front foot alone, and whatever time is waited it falls to the side by itself,
//! `ξ = p + (ξ₀ − p) e^{ωt}`: after half a second farther out than any step reaches. The rear foot is taken to its next footfall at once.

use kn_math::{DVec3, det};
use kn_person_motion::gait::SwingPath;
use kn_physics::World;

use super::lift::SLOPED;
use crate::leg::Leg;
use crate::rig::Person;

/// How high the toe hangs over the ground, m, before the rear foot counts as off it on ground that rises no more than [`SLOPED`], rise over run;
/// from [`STEEP`] on, not at all. On ground that rises less than [`LEVEL`] it never does: a walk there rolls off its toes and keeps its cadence (estimates).
const HANGS: f64 = 0.06;
const STEEP: f64 = 0.10;
const LEVEL: f64 = 0.02;

impl Person {
    /// Whether the rear foot (`side`) of a double support touches nothing any more and hangs higher over the ground than its slope lets pass,
    /// the ground read as rising from the front foot as it does to the footfall of `next`. Before a step up or a tread they wait: the body is
    /// brought over the front foot first ([`super::high`], [`super::treads`]).
    pub(super) fn hangs(&self, world: &World, side: usize, (next, heading): (&SwingPath, DVec3)) -> bool {
        if next.nose.is_some() || next.tread.is_some() || next.slope < LEVEL {
            return false;
        }
        let (rear, front) = (Leg::of(side), Leg::of(1 - side));
        let foot = self.body(rear.foot).and_then(|b| world.pose(b)).zip(self.spawned.get(rear.foot.index()));
        let (Some(a), Some(st), Some((pose, spawned))) =
            (self.ankle(world, rear.ankle), self.ankle(world, front.ankle), foot)
        else {
            return false;
        };
        let sole = self.sole_plan();
        let tipped = pose.rotation * spawned.inverse();
        let toe = a + tipped * (self.facing() * sole.toe.value() - DVec3::Y * sole.ankle.value());
        let k = next.slope;
        let ground = st.y - sole.ankle.value() + k * (toe - st).dot(heading);
        let lets = HANGS * (1.0 - det::clamp((k - SLOPED) / (STEEP - SLOPED), 0.0, 1.0));
        toe.y - ground > lets && self.ground_under(world, rear.foot).is_none()
    }
}
