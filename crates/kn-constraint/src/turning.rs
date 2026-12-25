//! Dry friction in a joint that closes a loop: a pin turning in its bush, a ball in its socket.
//!
//! A tree joint's friction row is on its coordinate (`rows.rs`, `joint_rows`). A loop joint has none: its row turns its
//! two bodies against each other, about the pin's axis or, for a ball, about each of the world's, bounded by the
//! breakaway torque, a ball's three together (`block/ball.rs`). Sticking, it holds the turn between them where its velocity takes it from the substep's start,
//! as a tree joint's does (`project.rs`), so a linkage held by its pins' friction does not creep; the turn at the
//! start is kept with the joint (`JointEntry::turned`), a body having no coordinate to read it from. Slipping, it
//! leaves its place to the rows that keep the loop shut.

use kn_articulation::{JointEntry, JointKind, JointPlace};
use kn_body::Pose;
use kn_math::{DQuat, DVec3};

use crate::Scene;
use crate::part::Part;
use crate::rows::{Kind, NO_FAST, Owner, Row, Side, Slid};
use crate::view::View;

/// A loop joint's breakaway torque, if it has one, N·m.
fn torque(j: &JointEntry) -> Option<f64> {
    let t = j.desc.friction.torque.value();
    (j.place == JointPlace::Loop && j.desc.kind != JointKind::Fixed && t > 0.0).then_some(t)
}

/// A joint's two frames where its bodies stand.
fn frames(view: &impl View, j: &JointEntry) -> (DQuat, DQuat) {
    (view.pose_of(j.parent).rotation * j.desc.frame_parent, view.pose_of(j.child).rotation * j.desc.frame_child)
}

/// Which of a loop joint's kept impulses is its friction's about axis `dof`: a pin's two rows across its axis take the
/// two before it; a ball has no other turning rows.
pub(crate) fn slot(kind: JointKind, dof: usize) -> usize {
    match kind {
        JointKind::Hinge { .. } | JointKind::Pin { .. } => 5,
        _ => 3 + dof,
    }
}

impl Scene<'_> {
    /// Keeps how each loop joint with friction stands turned, at a substep's start.
    pub(crate) fn keep_turned(&mut self) {
        for at in 0..self.lone.roster.loops.len() {
            let Some(&ji) = self.lone.roster.loops.get(at) else { continue };
            let Some(turned) = self.joints.get(ji).filter(|j| torque(j).is_some()).map(|j| {
                let (a, b) = frames(self, j);
                a.inverse() * b
            }) else {
                continue;
            };
            if let Some(j) = self.joints.get_mut(ji) {
                j.turned = turned;
            }
        }
    }

    /// Whether joint `ji` slips along `dof`, on `sides`, as this substep starts: as it did over the last.
    pub(crate) fn slid(&self, ji: usize, dof: usize, sides: &[Side]) -> Slid {
        let ends = |s: &Side| match s {
            Side::Still => false,
            Side::Body { tree, .. } | Side::Dof { tree, .. } => self.lone.end_trees.binary_search(tree).is_ok(),
        };
        if sides.iter().any(ends) {
            Slid::Whole
        } else if self.joints.get(ji).and_then(|j| j.slid.get(dof)).is_some_and(|&s| s) {
            Slid::Now
        } else {
            Slid::No
        }
    }

    /// The friction rows of loop joint `ji` between its two frames as they stand.
    pub(crate) fn turning_rows(&self, ji: usize, (fa, fb): (Pose, Pose), rows: &mut Vec<Row>) {
        let Some((j, torque)) = self.joints.get(ji).and_then(|j| Some((j, torque(j)?))) else { return };
        let max = torque * self.substep();
        let axes = match j.desc.kind {
            JointKind::Hinge { .. } | JointKind::Pin { .. } => vec![fa.rotation * DVec3::X],
            _ => vec![DVec3::X, DVec3::Y, DVec3::Z],
        };
        for (dof, e) in axes.into_iter().enumerate() {
            let sides = [
                self.body_side(j.parent, DVec3::ZERO, fa.position, -e),
                self.body_side(j.child, DVec3::ZERO, fb.position, e),
                Side::Still,
            ];
            rows.push(Row {
                sides,
                kind: Kind::Bounded { max, slid: self.slid(ji, dof, &sides) },
                owner: Owner::JointFriction { joint: ji, dof },
                c: 0.0,
                mass: 0.0,
                share: 1.0,
                fast: NO_FAST,
                lambda: 0.0,
                held: 0.0,
            });
        }
    }
}

impl Part<'_> {
    /// How far loop joint `j` has turned along its friction row since the substep's start.
    pub(crate) fn turned(&self, j: &JointEntry, row: &Row) -> Option<f64> {
        let e = match row.sides {
            [_, Side::Body { j, .. }, _] => j.ang,
            [Side::Body { j, .. }, _, _] => -j.ang,
            _ => return None,
        };
        let (a, b) = frames(self, j);
        Some((a * kn_math::rotation_vector(a.inverse() * b * j.turned.inverse())).dot(e))
    }
}
