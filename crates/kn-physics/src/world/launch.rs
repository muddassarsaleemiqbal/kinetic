//! A machine set down already moving: a teleport whose joints keep turning, as a far vehicle's wheels do when it comes
//! near (`docs/design/lod-systems.md` §3.2).

use kn_articulation::{JointKind, JointPlace};
use kn_body::{Place, Pose};
use kn_math::DVec3;

use super::{BodyId, JointId, TeleportError, World};

impl World {
    /// Moves a body and the whole free tree it belongs to rigidly to `pose` with the given velocities (m/s, rad/s), as
    /// [`World::teleport`] does, and starts each hinge of `turning` on that tree at the part along its axis of the
    /// angular velocity given with it: its child's relative to its parent's, world axes, rad/s. Every other joint comes to
    /// rest. A joint that is no hinge of the tree is passed over.
    ///
    /// # Errors
    ///
    /// [`World::teleport`]'s, or a rate that is not finite.
    pub fn launch(
        &mut self,
        body: BodyId,
        pose: Pose,
        (velocity, spin): (DVec3, DVec3),
        turning: &[(JointId, DVec3)],
    ) -> Result<(), TeleportError> {
        if turning.iter().any(|(_, w)| !w.is_finite()) {
            return Err(TeleportError::NotFinite);
        }
        self.teleport(body, pose, velocity, spin)?;
        let Some(Place::Link { tree, .. }) = self.bodies.get(self.at(body)).map(|b| b.place) else { return Ok(()) };
        for &(joint, turn) in turning {
            let Some(entry) = self.joints.get(self.joint_at(joint)) else { continue };
            let (JointPlace::Tree { tree: on, link }, JointKind::Hinge { .. }) = (entry.place, entry.desc.kind) else {
                continue;
            };
            if on != tree {
                continue;
            }
            // The hinge's axis on its child, which turns about it.
            let Some(axis) = self
                .bodies
                .get(entry.child)
                .zip(self.trees.get(tree).and_then(|t| t.links.get(link)))
                .map(|(b, l)| b.pose_in(l.pose).rotation * (entry.desc.frame_child * DVec3::X))
            else {
                continue;
            };
            if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link)) {
                l.qd = DVec3::X * turn.dot(axis);
            }
        }
        if let Some(t) = self.trees.get_mut(tree) {
            t.sync_velocities(&self.statics);
        }
        Ok(())
    }
}
