//! A person put in the world in a posture of their own and on the move, as someone sitting in a cab is.

use kn_math::{DQuat, DVec3};
use kn_person_body::{Joint, Layout, Segment};
use kn_physics::Pose;

/// Where a body starts: its joints' offsets from their rests, as a [`crate::Posture`] has them, its pelvis, and the motion it
/// shares with what it was on: the velocity of a point, the turning about it, and the point.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Start {
    pub(crate) offsets: [DQuat; 14],
    pub(crate) pelvis: Pose,
    pub(crate) moving: [DVec3; 3],
}

impl Start {
    /// Every segment's pose, down from the pelvis, for a body that would stand at `standing`, leaned by `lean` about `pivot`
    /// at `at`.
    pub(crate) fn poses(
        &self,
        layout: &Layout,
        &(at, lean, pivot): &(Pose, DQuat, DVec3),
        standing: &[Pose; 15],
    ) -> [Pose; 15] {
        let mut now = *standing;
        if let Some(p) = now.get_mut(Segment::Pelvis.index()) {
            *p = self.pelvis;
        }
        for joint in Joint::ALL {
            let (p, c) = (joint.parent().index(), joint.child().index());
            let (Some(place), Some(pp), Some(pc), Some(&parent), Some(&offset)) =
                (layout.joint(joint), standing.get(p), standing.get(c), now.get(p), self.offsets.get(joint.index()))
            else {
                continue;
            };
            let anchor = at.transform_point(pivot + lean * (place.anchor - pivot));
            let rotation = parent.rotation * offset * (pp.rotation.inverse() * pc.rotation);
            let on_child = pc.inverse().transform_point(anchor);
            let position = parent.transform_point(pp.inverse().transform_point(anchor)) - rotation * on_child;
            if let Some(slot) = now.get_mut(c) {
                *slot = Pose { position, rotation };
            }
        }
        now
    }

    /// The velocity and the turning of the point `at`.
    pub(crate) fn velocity_at(&self, at: DVec3) -> (DVec3, DVec3) {
        let [v, w, about] = self.moving;
        (v + w.cross(at - about), w)
    }
}

/// Where `joint` is on its parent, in the parent's own axes, for a body that would stand at `standing` as [`Start::poses`]
/// has it.
pub(crate) fn anchor(
    layout: &Layout,
    &(at, lean, pivot): &(Pose, DQuat, DVec3),
    standing: &[Pose; 15],
    joint: Joint,
) -> Option<DVec3> {
    let anchor = at.transform_point(pivot + lean * (layout.joint(joint)?.anchor - pivot));
    Some(standing.get(joint.parent().index())?.inverse().transform_point(anchor))
}
