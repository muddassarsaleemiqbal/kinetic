//! A body hung from another on several isolators (`kn-articulation`, `mounts.rs`): one bushing joint at the mounts'
//! elastic centre whose force is the mounts' own, each at its place with its own snubber.

use kn_articulation::{JointPlace, JointPos, Mount, Mounting};
use kn_body::Pose;
use kn_math::DVec3;

use super::{BodyId, JointError, JointId, World};
use crate::{JointDesc, JointKind};

/// What one mount carries now ([`World::mount_forces`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MountForce {
    /// Where it holds the joint's child, world, m.
    pub point: DVec3,
    /// How far it is stretched from rest, world, m.
    pub stretch: DVec3,
    /// The force it puts on the joint's child ([`World::joint_bodies`]), world, N: its parent takes the opposite at
    /// the same point.
    pub force: DVec3,
}

impl World {
    /// Hangs `child` from `parent` on `mounting`, made from mounts in `parent`'s coordinates, each at rest where the
    /// two bodies stand now. The joint is a tree joint like any bushing's; [`World::mount_forces`] reads its mounts.
    ///
    /// # Errors
    ///
    /// As [`World::add_joint`]: [`JointError::LoopKindUnsupported`] when `child` already hangs from something.
    pub fn add_mounting(&mut self, parent: BodyId, child: BodyId, mounting: &Mounting) -> Result<JointId, JointError> {
        let (Some(p), Some(c)) = (self.pose(parent), self.pose(child)) else { return Err(JointError::NoSuchBody) };
        let frame = p.compose(&Pose::new(mounting.centre, mounting.frame));
        let mut desc = JointDesc::new(JointKind::Bushing(mounting.bushing), mounting.centre, DVec3::ZERO, DVec3::X);
        desc.frame_parent = mounting.frame;
        desc.anchor_child = c.inverse().transform_point(frame.position);
        desc.frame_child = c.rotation.inverse() * frame.rotation;
        let joint = self.add_joint(parent, child, &desc)?;
        self.put_mounts(self.joint_at(joint), &mounting.mounts);
        Ok(joint)
    }

    /// Hangs joint `ji`, by index, a bushing in a tree, on `mounts`, given in its frame.
    pub(super) fn put_mounts(&mut self, ji: usize, mounts: &[Mount]) {
        let substep = self.settings.step.value() / f64::from(u32::try_from(self.settings.substeps.max(1)).unwrap_or(1));
        if let Some(JointPlace::Tree { tree, link }) = self.joints.get(ji).map(|j| j.place)
            && let Some(t) = self.trees.get_mut(tree)
        {
            t.hold_on_mounts(link, mounts, substep);
        }
    }

    /// The mounts joint `ji`, by index, hangs on; none for any other joint.
    pub(super) fn mounts_of(&self, ji: usize) -> Vec<Mount> {
        let Some(JointPlace::Tree { tree, link }) = self.joints.get(ji).map(|j| j.place) else { return Vec::new() };
        let slide = self.trees.get(tree).and_then(|t| t.links.get(link)).and_then(|l| l.slide.as_deref());
        slide.map_or_else(Vec::new, |s| s.mounts.clone())
    }

    /// What each mount of a mounting's joint carries now, in the order the mounts were given; empty for any other
    /// joint and a broken one.
    #[must_use]
    pub fn mount_forces(&self, joint: JointId) -> Vec<MountForce> {
        let Some(j) = self.joints.get(self.joint_at(joint)) else { return Vec::new() };
        let JointPlace::Tree { tree, link } = j.place else { return Vec::new() };
        let Some(l) = self.trees.get(tree).and_then(|t| t.links.get(link)) else { return Vec::new() };
        let (JointPos::Bushing { travel, rot }, Some(slide)) = (l.q, l.slide.as_deref()) else { return Vec::new() };
        let frame = self.pose_of(j.parent).compose(&Pose::new(j.desc.anchor_parent, j.desc.frame_parent));
        let back = frame.rotation.inverse();
        kn_articulation::mount_loads(&slide.mounts, (travel, rot), (back * slide.rate, back * l.qd))
            .map(|m| MountForce {
                point: frame.transform_point(m.arm),
                stretch: frame.rotation * m.stretch,
                force: frame.rotation * m.force,
            })
            .collect()
    }
}
