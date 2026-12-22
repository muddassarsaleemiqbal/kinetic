//! Joints with play (plan 1.25): a hinge or ball worn loose in its bush ([`World::set_joint_clearance`]), as a dry pin
//! wears (`kn-wear`, `Bush`). Its rows are `kn-constraint`'s `loose.rs`.

use kn_articulation::{ExternalSide, JointPlace};
use kn_math::DVec3;
use kn_units::{Meters, Radians, RadiansPerSecond};

use super::{JointId, World};
use crate::{JointKind, JointMotion};

impl World {
    /// Gives a hinge or a ball radial play: its pin's centre moves freely within `clearance` of its bush's, and strikes
    /// the wall past it. Zero leaves it none. A hinge inside a tree becomes a joint the solver closes a loop with, its
    /// two sides trees of their own, so a machine is given play where it is worn, not everywhere. The joint keeps its
    /// id, its loads ([`World::joint_load`]) and a pin its angle ([`World::joint_motion`]); its own dry friction goes.
    ///
    /// Returns `false`, changing nothing, for a joint that is not in this world, is broken, is not a hinge or a ball, or
    /// has stops, a spring, a drive, or a coupling or external row on it, and for a clearance that is not finite or is
    /// negative; the refusal is counted ([`World::refused`]).
    pub fn set_joint_clearance(&mut self, joint: JointId, clearance: Meters) -> bool {
        self.unlock_joint(joint);
        let ji = self.joint_at(joint);
        let sound = clearance.value().is_finite() && clearance.value() >= 0.0;
        let Some(kind) = self.loose_kind(ji, clearance).filter(|_| sound) else {
            self.refused += 1;
            return false;
        };
        if let Some(JointPlace::Tree { .. }) = self.joints.get(ji).map(|j| j.place) {
            self.let_part(ji, |world| world.cut_to_loop(ji));
        }
        self.edits += 1;
        if let Some(j) = self.joints.get_mut(ji) {
            j.desc.kind = kind;
        }
        self.wake_joint(ji);
        true
    }

    /// The kind joint `ji` is with play `clearance`, if it may have any.
    fn loose_kind(&self, ji: usize, clearance: Meters) -> Option<JointKind> {
        let j = self.joints.get(ji).filter(|j| j.place != JointPlace::Broken)?;
        let driven = j.drive != 0.0
            || j.drive_damping != 0.0
            || j.desc.compliance != kn_articulation::Compliance::default()
            || self.couplings.iter().any(|c| c.terms.iter().any(|&(k, _)| k == ji))
            || self
                .externals
                .iter()
                .flat_map(|e| e.sides.iter().flatten())
                .any(|s| matches!(s, ExternalSide::Dof { joint, .. } if *joint == ji));
        match j.desc.kind {
            _ if driven => None,
            JointKind::Hinge { limits: None } | JointKind::Pin { .. } => Some(JointKind::Pin { clearance }),
            JointKind::Ball | JointKind::Socket { .. } => Some(JointKind::Socket { clearance }),
            _ => None,
        }
    }

    /// Cuts the tree at joint `ji` and leaves the joint holding its two sides as a loop joint does.
    fn cut_to_loop(&mut self, ji: usize) {
        let Some(child) = self.joints.get(ji).map(|j| j.child) else { return };
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        self.explode_of(child);
        let Some(j) = self.joints.get_mut(ji) else { return };
        let JointPlace::Tree { tree, link } = j.place else { return };
        j.place = JointPlace::Loop;
        (j.lambda, j.before, j.lambda_step) = ([0.0; 6], [0.0; 6], 0.0);
        self.split(tree, link);
    }

    /// A loose pin's angle and rate about its bush's axis, from its bodies.
    pub(super) fn pin_motion(&self, ji: usize) -> Option<JointMotion> {
        let j = self.joints.get(ji).filter(|j| j.place == JointPlace::Loop)?;
        let JointKind::Pin { .. } = j.desc.kind else { return None };
        let frame = self.pose_of(j.parent).rotation * j.desc.frame_parent;
        let turn = frame.inverse() * self.pose_of(j.child).rotation * j.desc.frame_child;
        let angle = kn_math::angle_about(turn, DVec3::X);
        let spin = |b: usize| self.velocity(self.body_id(b)).map_or(DVec3::ZERO, |v| v.1);
        let rate = (spin(j.child) - spin(j.parent)).dot(frame * DVec3::X);
        Some(JointMotion::Turning { angle: Radians::new(angle), rate: RadiansPerSecond::new(rate) })
    }
}
