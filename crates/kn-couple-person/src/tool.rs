//! A tool in a hand: picked up, brought where it is wanted, and put down (`person-motion-interaction.md` §3.4; decisions §1216).
//!
//! The fingers close round a tool's handle and hold it every way at once, so a tool in the hand is a part of the hand: a stiff joint between the two bodies, whose load is the tool's
//! weight and whatever it touches. To bring its tip somewhere the arm is solved for the hand that puts it there ([`InHand::grip`], [`Person::work`]).

use kn_math::{DQuat, DVec3};
use kn_person_body::skeleton::Side;
use kn_person_interact::reach::Grip;
use kn_physics::{BodyId, JointDesc, JointId, JointKind, Pose, World};

use crate::hands::arm_of;
use crate::rig::{Person, SpawnError};

/// How near its handle a hand closes, m (an estimate).
const CLOSES: f64 = 0.03;

/// A tool in a hand.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct InHand {
    /// The tool.
    pub tool: BodyId,
    joint: JointId,
    /// Where on it the palm is, in its frame, and its rotation in the hand's own from hanging at rest.
    at: DVec3,
    turned: DQuat,
}

impl InHand {
    /// Where the palm is on it, in its frame.
    #[must_use]
    pub const fn at(&self) -> DVec3 {
        self.at
    }

    /// The hand lets go of it.
    pub fn put_down(self, world: &mut World) {
        world.break_joint_now(self.joint);
    }

    /// Where the hand goes for the tool to stand at `to`.
    #[must_use]
    pub fn grip(&self, to: Pose) -> Grip {
        Grip { point: to.transform_point(self.at), hand: to.rotation * self.turned.inverse() }
    }
}

impl Person {
    /// Closes the `side` hand on `tool`'s handle at `at` in the tool's frame, if it is there.
    ///
    /// # Errors
    ///
    /// A joint the world refuses.
    pub fn pick_up(
        &self,
        world: &mut World,
        side: Side,
        (tool, at): (BodyId, DVec3),
    ) -> Result<Option<InHand>, SpawnError> {
        let handle = world.pose(tool).ok_or(SpawnError::Body)?;
        let point = handle.transform_point(at);
        if self.grip_point(world, side).is_none_or(|p| (p - point).length() > CLOSES) {
            return Ok(None);
        }
        let (_, [.., segment]) = arm_of(side);
        let body = self.body(segment).ok_or(SpawnError::Body)?;
        let palm = world.pose(body).ok_or(SpawnError::Body)?;
        let mut held = JointDesc::new(JointKind::Fixed, palm.inverse().transform_point(point), at, DVec3::X);
        (held.frame_parent, held.frame_child) = (palm.rotation.inverse() * handle.rotation, DQuat::IDENTITY);
        let joint = world.add_joint(body, tool, &held).map_err(|_| SpawnError::Joint)?;
        let hanging = palm.rotation * self.facing_x(segment).ok_or(SpawnError::Body)?.inverse();
        // The palm as it closed, not quite where it was meant to.
        let at = self.grip_point(world, side).map_or(at, |p| handle.inverse().transform_point(p));
        Ok(Some(InHand { tool, joint, at, turned: hanging.inverse() * handle.rotation }))
    }
}
