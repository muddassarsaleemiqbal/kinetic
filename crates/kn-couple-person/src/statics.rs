//! Each joint's static torque: what its drive must give to hold the body where it stands against gravity, fed
//! forward so the drives' springs hold the posture without sagging.
//!
//! For a joint whose child's subtree hangs free (the trunk, the head, an arm, a swinging leg), the torque on the child
//! is minus gravity's moment on that subtree about the joint. For a leg joint whose foot stands, the ground's push
//! on that foot (its share of the weight, through its centre of pressure) is added to the subtree's loads, and the
//! foot's own weight is taken at its ankle (and a load a hand holds, at its grip): the ground under the foot carries the foot's moment about the ankle, the
//! ankle's pitch drive being slack and the balance torque passing from the ground to the shank ([`crate::hold`]), so
//! the leg feels the foot's weight only as a load through the ankle.

use std::sync::LazyLock;

use kn_math::DVec3;
use kn_person_body::{Joint, Segment};
use kn_physics::World;

use crate::rig::Person;

/// A foot's support: where the ground's push acts and the push, world, N.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Support {
    /// The centre of pressure.
    pub at: DVec3,
    /// The push.
    pub force: DVec3,
    /// The ground's twist on the sole about the upright through `at`, N·m: what the friction under its ends makes.
    pub twist: f64,
}

impl Support {
    /// A support bearing `load`, N, straight up at `at`.
    #[must_use]
    pub fn up(at: DVec3, load: f64) -> Self {
        Self { at, force: DVec3::Y * load, twist: 0.0 }
    }
}

impl Person {
    /// The torque each joint's drive puts on its child to hold the body still as it stands now, world, with the
    /// feet's supports `feet` (left, right) where they stand.
    #[must_use]
    pub fn static_torques(&self, world: &World, feet: &[Option<Support>; 2]) -> [DVec3; 14] {
        self.static_torques_with(world, feet, &[None; 2])
    }

    /// [`Person::static_torques`] with a load on each hand (left, right): its point and its force on the hand,
    /// world.
    #[must_use]
    pub fn static_torques_with(
        &self,
        world: &World,
        feet: &[Option<Support>; 2],
        hands: &[Option<(DVec3, DVec3)>; 2],
    ) -> [DVec3; 14] {
        self.static_torques_under(world, feet, hands, world.settings().gravity)
    }

    /// [`Person::static_torques_with`] where gravity is `g`, world, m/s²: less the body's own acceleration, what its parts feel.
    #[must_use]
    pub fn static_torques_under(
        &self,
        world: &World,
        feet: &[Option<Support>; 2],
        hands: &[Option<(DVec3, DVec3)>; 2],
        g: DVec3,
    ) -> [DVec3; 14] {
        let lifted = self.lifted(world);
        let mut out = [DVec3::ZERO; 14];
        // What acts on each segment, a moment about one point and a force, and by the walk inward what acts on all beyond it too.
        let near = self.body(Segment::Pelvis).and_then(|b| world.pose(b)).map_or(DVec3::ZERO, |p| p.position);
        let mut on = [(DVec3::ZERO, DVec3::ZERO); 15];
        let mut load = |s: Segment, at: DVec3, force: DVec3, twist: f64| {
            if let Some((moment, sum)) = on.get_mut(s.index()) {
                *moment += (at - near).cross(force) + DVec3::Y * twist;
                *sum += force;
            }
        };
        for (s, lift) in Segment::ALL.into_iter().zip(lifted) {
            // Where its weight acts: a standing foot's is a load at its ankle (§367).
            let at = match s {
                Segment::FootLeft if feet.first().is_some_and(Option::is_some) => self.ankle(world, Joint::AnkleLeft),
                Segment::FootRight if feet.get(1).is_some_and(Option::is_some) => self.ankle(world, Joint::AnkleRight),
                _ => self.body(s).and_then(|b| world.pose(b)).map(|p| p.position),
            };
            if let (Some(at), Some(body)) = (at, self.layout.segment(s)) {
                load(s, at, g * body.mass.value() + DVec3::Y * lift, 0.0);
            }
        }
        for (foot, support) in [Segment::FootLeft, Segment::FootRight].into_iter().zip(feet) {
            if let Some(sp) = support {
                load(foot, sp.at, sp.force, sp.twist);
            }
        }
        for (hand, held) in [Segment::HandLeft, Segment::HandRight].into_iter().zip(hands) {
            if let Some((at, force)) = *held {
                load(hand, at, force, 0.0);
            }
        }
        // The joints' list goes outward.
        for (joint, slot) in Joint::ALL.iter().zip(out.iter_mut()).rev() {
            let (moment, force) = on.get(joint.child().index()).copied().unwrap_or_default();
            if let Some(a) = self.anchor(world, *joint) {
                *slot = (a - near).cross(force) - moment;
            }
            if let Some(up) = on.get_mut(joint.parent().index()) {
                *up = (up.0 + moment, up.1 + force);
            }
        }
        out
    }

    /// The joint's anchor, world, as its parent carries it.
    #[must_use]
    pub fn anchor(&self, world: &World, joint: Joint) -> Option<DVec3> {
        let parent = world.pose(self.body(joint.parent())?)?;
        let local = self.anchors.get(joint.index())?;
        Some(parent.position + parent.rotation * *local)
    }
}

/// Whether `segment` lies beyond `joint` in the tree rooted at the pelvis.
pub(crate) fn beyond(segment: Segment, joint: Joint) -> bool {
    /// By segment, then by joint: it is asked some 300 times for each person each step.
    static BEYOND: LazyLock<[[bool; 14]; 15]> =
        LazyLock::new(|| Segment::ALL.map(|s| Joint::ALL.map(|j| climbs(s, j))));
    BEYOND.get(segment.index()).and_then(|of| of.get(joint.index())).copied().unwrap_or(false)
}

/// The same, found by going up the tree from `segment`.
fn climbs(segment: Segment, joint: Joint) -> bool {
    let mut s = segment;
    for _ in 0..15 {
        if s == joint.child() {
            return true;
        }
        match Joint::ALL.iter().find(|j| j.child() == s) {
            Some(j) => s = j.parent(),
            None => return false,
        }
    }
    false
}
