//! Forward kinematics: link poses from joint positions, and each joint's motion subspace.

use kn_math::{DQuat, DVec3};

use super::{JointPos, Link, Parent, Tree};
use crate::joint::{JointDesc, JointKind};
use kn_body::Pose;
use kn_body::Sv;

/// The joint's own transform for its position: rotation about x, travel along x, a free rotation, or a bushing's travel
/// and rotation.
pub fn joint_transform(q: JointPos) -> Pose {
    match q {
        JointPos::None => Pose::IDENTITY,
        JointPos::Angle(a) => Pose::new(DVec3::ZERO, DQuat::from_rotation_x(a)),
        JointPos::Travel(d) => Pose::at(DVec3::new(d, 0.0, 0.0)),
        JointPos::Rot(r) => Pose::new(DVec3::ZERO, r),
        // The slide's travel, then the ball's turn about the frame it carries (`slide.rs`).
        JointPos::Bushing { travel, rot } => Pose::new(travel, rot),
    }
}

/// The joint frame in the parent body's coordinates.
pub fn parent_frame(desc: &JointDesc) -> Pose {
    Pose::new(desc.anchor_parent, desc.frame_parent)
}

/// The joint frame in the child body's coordinates.
pub fn child_frame(desc: &JointDesc) -> Pose {
    Pose::new(desc.anchor_child, desc.frame_child)
}

/// The pose of the body a link hangs from: a static body's, another link's, or `None` for a free root.
pub fn parent_pose(links: &[Link], statics: &[Pose], parent: Parent) -> Option<Pose> {
    match parent {
        Parent::Free => None,
        Parent::World(s) => statics.get(s).copied(),
        Parent::Link(p) => links.get(p).map(|l| l.pose),
    }
}

/// Where a tree's joints and links stood ([`Tree::placed`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Placed {
    links: Vec<(JointPos, Pose)>,
    stale: Vec<bool>,
}

impl Placed {
    /// Each link's joint position.
    pub fn joints(&self) -> impl Iterator<Item = &JointPos> {
        self.links.iter().map(|(q, _)| q)
    }
}

impl Tree {
    /// Brings link `i`'s pose up to its joint positions after [`Tree::displace_joints`]: its own and its stale
    /// ancestors', parents first, as [`Tree::forward_kinematics`] finds them. Nothing to do when no link is stale.
    pub fn fresh_path(&mut self, statics: &[Pose], i: usize) {
        if self.stale.is_empty() {
            return;
        }
        let mut path = core::mem::take(&mut self.path);
        path.clear();
        let mut at = Some(i);
        while let Some(k) = at {
            if !self.stale.get(k).copied().unwrap_or(false) {
                break;
            }
            path.push(k);
            at = match self.links.get(k).map(|l| l.parent) {
                Some(Parent::Link(p)) => Some(p),
                _ => None,
            };
        }
        for &k in path.iter().rev() {
            self.pose_from_parent(statics, k);
            if let Some(s) = self.stale.get_mut(k) {
                *s = false;
            }
        }
        self.path = path;
    }

    /// Where its joints and its links stand, for [`Tree::put_back`].
    #[must_use]
    pub fn placed(&self) -> Placed {
        Placed { links: self.links.iter().map(|l| (l.q, l.pose)).collect(), stale: self.stale.clone() }
    }

    /// Whether its joints, and its root if it is free, stand just as they did.
    #[must_use]
    pub fn stands(&self, placed: &Placed) -> bool {
        let root = |links: Option<Pose>| if self.is_free() { links } else { None };
        root(self.links.first().map(|l| l.pose)) == root(placed.links.first().map(|l| l.1))
            && self.links.iter().map(|l| &l.q).eq(placed.joints())
    }

    /// Puts its joints and its links back where they stood.
    pub fn put_back(&mut self, placed: &Placed) {
        for (l, &(q, pose)) in self.links.iter_mut().zip(&placed.links) {
            (l.q, l.pose) = (q, pose);
        }
        self.stale.clone_from(&placed.stale);
    }

    /// Finds its articulated inertias and its links' answers again where it stands now, through a substep `h`, for a projection that has moved it far from where they were
    /// found. Its velocities and accelerations are then not the substep's: for a copy ([`Tree::stand_as`]). `false` if they are singular.
    pub fn found_anew(&mut self, statics: &[Pose], h: f64) -> bool {
        self.refresh_poses(statics);
        let found = self.articulated_body_with(statics, DVec3::ZERO, (0.0, h), Some(crate::dynamics::BALL_CONDITION));
        self.compute_omega();
        found
    }

    /// Stands its links as `other`'s stand, the same tree moved, all else its own.
    pub fn stand_as(&mut self, other: &Self) {
        for (l, o) in self.links.iter_mut().zip(&other.links) {
            (l.q, l.pose) = (o.q, o.pose);
        }
        self.stale.clone_from(&other.stale);
    }

    /// Brings every link's pose up to its joint positions if any lags them ([`Tree::displace_joints`]).
    pub fn refresh_poses(&mut self, statics: &[Pose]) {
        if !self.stale.is_empty() {
            self.forward_kinematics(statics);
            self.stale.clear();
        }
    }

    /// Link `i`'s pose from its parent's and its joint position (a free root keeps its own).
    fn pose_from_parent(&mut self, statics: &[Pose], i: usize) {
        let Some(link) = self.links.get(i) else { return };
        let (Some(base), Some((_, desc))) = (parent_pose(&self.links, statics, link.parent), link.joint) else {
            return;
        };
        let pose =
            base.compose(&parent_frame(&desc)).compose(&joint_transform(link.q)).compose(&child_frame(&desc).inverse());
        if let Some(l) = self.links.get_mut(i) {
            l.pose = pose;
        }
    }

    /// Recomputes every jointed link's pose from its parent's pose and its joint position.
    pub fn forward_kinematics(&mut self, statics: &[Pose]) {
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
    pub fn motion_subspace(&self, i: usize, statics: &[Pose]) -> ([Sv; 3], usize) {
        let s = [Sv::ZERO; 3];
        let Some(link) = self.links.get(i) else { return (s, 0) };
        let (Some(base), Some((_, desc))) = (parent_pose(&self.links, statics, link.parent), link.joint) else {
            return (s, 0);
        };
        let frame = base.compose(&parent_frame(&desc)).compose(&joint_transform(link.q));
        subspace(desc.kind, frame, link.pose.position)
    }

    /// The world pose of link `i`'s joint frame (the child side, at the anchor).
    pub fn joint_frame(&self, i: usize) -> Option<Pose> {
        let link = self.links.get(i)?;
        let (_, desc) = link.joint?;
        Some(link.pose.compose(&child_frame(&desc)))
    }
}

/// A joint's motion subspace about its link's centre of mass at `position`, its joint frame `frame` (RBDA section
/// 4.4): shared by [`Tree::motion_subspace`] and the branch-by-branch step's forward kinematics.
pub(crate) fn subspace(kind: JointKind, frame: Pose, position: DVec3) -> ([Sv; 3], usize) {
    let mut s = [Sv::ZERO; 3];
    let p = frame.position - position;
    let axis = frame.rotation * DVec3::X;
    let n = match kind {
        JointKind::Fixed | JointKind::Pin { .. } | JointKind::Socket { .. } => 0,
        JointKind::Hinge { .. } => {
            s[0] = Sv::new(axis, p.cross(axis));
            1
        }
        JointKind::Slider { .. } => {
            s[0] = Sv::new(DVec3::ZERO, axis);
            1
        }
        // A bushing's subspace here is its ball's, at the frame its slide carries; the slide's is its own
        // (`slide.rs`).
        JointKind::Ball | JointKind::Bushing(_) => {
            for (col, e) in s.iter_mut().zip([DVec3::X, DVec3::Y, DVec3::Z]) {
                *col = Sv::new(e, p.cross(e));
            }
            3
        }
    };
    (s, n)
}
