//! Getting up from lying face down, through the joints' drives alone (§4.4, `docs/decisions.md` §401).
//!
//! The push-up stage in two parts. First the hands are placed beside the chest, a little outside and behind the
//! shoulders, the elbows bent out and up: each arm's shoulder and elbow are set by a two-link solve for the wrist,
//! the arm's twist set so the elbow bends in the plane of the solve. Only then do the arms push: the upper arms
//! straight down and the elbows straight, the thighs down and the shanks back. Aimed at once, the arms lying along
//! the sides could not lift a chest pressed onto them: the shoulders stood 60–70° off their aim at 95 N·m and the
//! hands never moved. Pushed from beside the chest, the body comes up onto its hands and feet, the hips high, the
//! centre of mass past §4.4's 0.40 of its standing height.
//!
//! The rise from there is [`crate::lunge`]'s. The roll of a body lying face up is not driven yet: the body holds its
//! brace, and the fall machine's stuck guard asks for the stand-clear prompt after 3 s.

use kn_math::{DMat3, DQuat, DVec3, det};
use kn_person_body::Joint;
use kn_physics::World;

use crate::hold::Posture;
use crate::rig::Person;
use crate::step::flat;

/// How long the hands are given to come beside the chest before the arms push, s (estimate: §4.4 gives the whole
/// push-up 0.5–0.7 s).
pub const PLACING: f64 = 0.4;
/// Where each hand is placed: out from the shoulder, back from it toward the feet, and the wrist's height over the
/// ground, m (estimates: a push-up's hands, the palm's thickness).
const OUT: f64 = 0.12;
const BACK: f64 = 0.05;
const WRIST: f64 = 0.04;
/// The shoulders, elbows and wrists, left then right.
const ARMS: [(Joint, Joint, Joint, f64); 2] = [
    (Joint::ShoulderLeft, Joint::ElbowLeft, Joint::WristLeft, 1.0),
    (Joint::ShoulderRight, Joint::ElbowRight, Joint::WristRight, -1.0),
];

impl Person {
    /// The push-up's posture, `t` s into it, the body lying face down with its head toward `ahead` (horizontal) and
    /// its left side toward `left` (world): the hands placed beside the chest, then the push onto hands and feet.
    pub(crate) fn pushing_up(&self, world: &World, t: f64, ahead: DVec3, left: DVec3) -> Posture {
        let mut posture = Posture::default();
        let down = DVec3::NEG_Y;
        let mut set = |j: Joint, q: Option<DQuat>| {
            if let (Some(o), Some(q)) = (posture.offsets.get_mut(j.index()), q) {
                *o = q;
            }
        };
        if t < PLACING {
            for (shoulder, elbow, wrist, side) in ARMS {
                let out = flat(left * side).normalize_or(DVec3::ZERO);
                let Some(s) = self.anchor(world, shoulder) else { continue };
                let at = flat(s) + out * OUT - ahead * BACK + DVec3::Y * WRIST;
                if let Some((q_s, q_e)) = self.arm_to(world, (shoulder, elbow, wrist), at, out + DVec3::Y) {
                    set(shoulder, Some(q_s));
                    set(elbow, Some(q_e));
                }
            }
            return posture;
        }
        for joint in [Joint::ShoulderLeft, Joint::ShoulderRight, Joint::HipLeft, Joint::HipRight] {
            set(joint, self.child_toward(world, joint, down));
        }
        for joint in [Joint::KneeLeft, Joint::KneeRight] {
            set(joint, self.child_toward(world, joint, -ahead));
        }
        posture
    }

    /// The shoulder's and the elbow's offsets that put the wrist at `at` (world), the elbow bent toward `hint`, for
    /// the arm's `(shoulder, elbow, wrist)`: the two-link solve by the cosine rule, the upper arm then turned from its
    /// spawn so its long axis lies along the solve and the elbow's axis across its plane.
    pub(crate) fn arm_to(
        &self,
        world: &World,
        (shoulder, elbow, wrist): (Joint, Joint, Joint),
        at: DVec3,
        hint: DVec3,
    ) -> Option<(DQuat, DQuat)> {
        let (a_s, a_e, a_w) =
            (self.layout.joint(shoulder)?.anchor, self.layout.joint(elbow)?.anchor, self.layout.joint(wrist)?.anchor);
        let (l1, l2) = ((a_e - a_s).length(), (a_w - a_e).length());
        let s = self.anchor(world, shoulder)?;
        let to = at - s;
        let d = det::clamp(to.length(), (l1 - l2).abs() + 1e-3, l1 + l2 - 1e-3);
        let w = to.normalize_or(DVec3::NEG_Y);
        // The angle at the shoulder between the line to the wrist and the upper arm.
        let alpha = det::acos(det::clamp((l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d), -1.0, 1.0));
        let across = (hint - w * hint.dot(w)).normalize_or(DVec3::Y);
        let u = w * det::cos(alpha) + across * det::sin(alpha);
        let f = (s + w * d - (s + u * l1)).normalize_or(u);
        let bend = det::acos(det::clamp(u.dot(f), -1.0, 1.0));
        // The upper arm's spawn frame (its long axis and the elbow's axis), carried onto (u, n).
        let d0 = (a_e - a_s).normalize_or(DVec3::NEG_Y);
        let a0 = self.layout.joint(elbow)?.axis;
        let a0 = (a0 - d0 * a0.dot(d0)).normalize_or(DVec3::Z);
        let n = if bend > 1e-3 { u.cross(f).normalize_or(a0) } else { a0 };
        let turn = DMat3::from_cols(u, n, u.cross(n)) * DMat3::from_cols(d0, a0, d0.cross(a0)).transpose();
        let parent = world.pose(self.body(shoulder.parent())?)?.rotation;
        let spawned = *self.spawned.get(shoulder.child().index())?;
        let rest = *self.rest.get(shoulder.index())?;
        let q_s = parent.inverse() * (DQuat::from_mat3(&turn) * spawned) * rest.inverse();
        Some((q_s, self.flexed(elbow, bend)?))
    }

    /// The offset of `joint` that points its child segment, which hung down at the spawn, along `toward` (world),
    /// turned from the way it hung by the shortest arc.
    pub(crate) fn child_toward(&self, world: &World, joint: Joint, toward: DVec3) -> Option<DQuat> {
        let parent = world.pose(self.body(joint.parent())?)?.rotation;
        let spawned = *self.spawned.get(joint.child().index())?;
        let rest = *self.rest.get(joint.index())?;
        let want = DQuat::from_rotation_arc(DVec3::NEG_Y, toward.normalize_or(DVec3::NEG_Y)) * spawned;
        Some(parent.inverse() * want * rest.inverse())
    }

    /// The offset of hinge `joint` flexed by `angle` from its rest about its flexion axis, rad.
    pub(crate) fn flexed(&self, joint: Joint, angle: f64) -> Option<DQuat> {
        let axis = self.layout.joint(joint)?.axis;
        let parent = self.layout.segment(joint.parent())?.rotation;
        Some(DQuat::from_axis_angle(parent.inverse() * axis, angle))
    }
}
