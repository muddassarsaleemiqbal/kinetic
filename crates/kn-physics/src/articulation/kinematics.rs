//! Forward kinematics: link poses from joint positions, and each joint's motion subspace.

use kn_math::{DQuat, DVec3};

use super::{JointPos, Link, Parent, Tree};
use crate::joint::{JointDesc, JointKind};
use crate::pose::Pose;
use crate::spatial::Sv;

/// The joint's own transform for its position: rotation about x, travel along x, or a free rotation.
pub(crate) fn joint_transform(q: JointPos) -> Pose {
    match q {
        JointPos::None => Pose::IDENTITY,
        JointPos::Angle(a) => Pose::new(DVec3::ZERO, DQuat::from_rotation_x(a)),
        JointPos::Travel(d) => Pose::at(DVec3::new(d, 0.0, 0.0)),
        JointPos::Rot(r) => Pose::new(DVec3::ZERO, r),
    }
}

/// The joint frame in the parent body's coordinates.
pub(crate) fn parent_frame(desc: &JointDesc) -> Pose {
    Pose::new(desc.anchor_parent, desc.frame_parent)
}

/// The joint frame in the child body's coordinates.
pub(crate) fn child_frame(desc: &JointDesc) -> Pose {
    Pose::new(desc.anchor_child, desc.frame_child)
}

/// The pose of the body a link hangs from: a static body's, another link's, or `None` for a free root.
pub(crate) fn parent_pose(links: &[Link], statics: &[Pose], parent: Parent) -> Option<Pose> {
    match parent {
        Parent::Free => None,
        Parent::World(s) => statics.get(s).copied(),
        Parent::Link(p) => links.get(p).map(|l| l.pose),
    }
}

impl Tree {
    /// Recomputes every jointed link's pose from its parent's pose and its joint position.
    pub(crate) fn forward_kinematics(&mut self, statics: &[Pose]) {
        for i in 0..self.links.len() {
            let Some(link) = self.links.get(i) else { continue };
            let (Some(base), Some((_, desc))) = (parent_pose(&self.links, statics, link.parent), link.joint) else {
                continue;
            };
            let pose = base
                .compose(&parent_frame(&desc))
                .compose(&joint_transform(link.q))
                .compose(&child_frame(&desc).inverse());
            if let Some(l) = self.links.get_mut(i) {
                l.pose = pose;
            }
        }
    }

    /// The motion subspace of link `i`'s joint about the link's centre of mass (RBDA section 4.4), and its degrees
    /// of freedom. A hinge about axis `a` through `p` (relative to the centre of mass) moves it with `p × a`.
    pub(crate) fn motion_subspace(&self, i: usize, statics: &[Pose]) -> ([Sv; 3], usize) {
        let mut s = [Sv::ZERO; 3];
        let Some(link) = self.links.get(i) else { return (s, 0) };
        let (Some(base), Some((_, desc))) = (parent_pose(&self.links, statics, link.parent), link.joint) else {
            return (s, 0);
        };
        let frame = base.compose(&parent_frame(&desc)).compose(&joint_transform(link.q));
        let p = frame.position - link.pose.position;
        let axis = frame.rotation * DVec3::X;
        let n = match desc.kind {
            JointKind::Fixed => 0,
            JointKind::Hinge { .. } => {
                s[0] = Sv::new(axis, p.cross(axis));
                1
            }
            JointKind::Slider { .. } => {
                s[0] = Sv::new(DVec3::ZERO, axis);
                1
            }
            JointKind::Ball => {
                for (col, e) in s.iter_mut().zip([DVec3::X, DVec3::Y, DVec3::Z]) {
                    *col = Sv::new(e, p.cross(e));
                }
                3
            }
        };
        (s, n)
    }

    /// The world pose of link `i`'s joint frame (the child side, at the anchor).
    pub(crate) fn joint_frame(&self, i: usize) -> Option<Pose> {
        let link = self.links.get(i)?;
        let (_, desc) = link.joint?;
        Some(link.pose.compose(&child_frame(&desc)))
    }
}
