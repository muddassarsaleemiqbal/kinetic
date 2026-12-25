//! The ankles' stop at the end of their dorsiflexion (§1.4's range: 25°).
//!
//! A ball joint in `kn-physics` has no limits, and a standing ankle's pitch drive is slack (its balance torque passes
//! from the shank to the ground, [`crate::hold`]), so nothing kept the shank from leaning over the foot past the
//! range a real ankle has. Each ankle carries a one-sided row on its flexion: it stays slack while the ankle
//! dorsiflexes less than the end of its range, measured from the layout's neutral (the shank upright over a flat
//! foot), and stops the shank there. Leaning further then lifts the heel, the body turning over the toes, as a
//! person's does; landing a drop, the shank stops over the foot rather than folding onto it.
//!
//! The end is §1.4's 25° with the knee straight. The gastrocnemius crosses the knee as well as the ankle, so a bent
//! knee slackens it and the ankle reaches further, as a lunge's or a squat's does: the end moves out by up to
//! [`BENT`] as the knee bends to [`SLACK_KNEE`] (`docs/decisions.md` §400).

use kn_math::{DVec3, det, rotation_vector};
use kn_person_body::Joint;
use kn_physics::{ExternalKind, RowSide, World};

use crate::hold::Order;
use crate::rig::Person;

/// How far the carried gap may stray from the ankle's measured one before the row is set again, rad.
const STRAY: f64 = 1e-3;
/// The stop's stiffness past the end of the range, N·m/rad: an ankle carrying half the body leaning on its toes
/// (about 80 N·m) goes 3° past it (estimate; a joint's passive moment rises steeply at the end of its range, Riener
/// & Edrich, *J. Biomech.* 32, 1999).
const STIFFNESS: f64 = 1_500.0;
/// Its damping, N·m·s/rad (estimate: about two fifths of critical on half the body's inertia about the ankle, some
/// 37 kg·m²).
const DAMPING: f64 = 200.0;
/// How far the ankle's axis may turn before the row's direction is set again, rad.
const TURN: f64 = 1e-2;
/// How much further the ankle dorsiflexes with the knee bent and the gastrocnemius slack than with it straight, rad
/// (estimate, 10°: the knee-bent, weight-bearing lunge measure of ankle dorsiflexion reads well past the knee-straight
/// one; Bennell et al., *Aust. J. Physiother.* 44, 1998, for the measure).
pub const BENT: f64 = 10.0 * core::f64::consts::PI / 180.0;
/// The knee's flexion by which the gastrocnemius is slack and the ankle has all of [`BENT`], rad (estimate, 60°).
pub const SLACK_KNEE: f64 = 60.0 * core::f64::consts::PI / 180.0;

impl Person {
    /// The ankle `joint`'s dorsiflexion from the layout's neutral (the shank upright over a flat foot), rad: the
    /// foot's turn relative to the shank, toes up, about the ankle's medio-lateral axis.
    #[must_use]
    pub fn dorsiflexion(&self, world: &World, joint: Joint) -> Option<f64> {
        self.neutral_flexion(world, joint)
    }

    /// The end of the ankle `joint`'s dorsiflexion as its knee stands now, rad.
    #[must_use]
    pub fn dorsiflexion_end(&self, world: &World, joint: Joint) -> Option<f64> {
        let knee = match joint {
            Joint::AnkleLeft => Joint::KneeLeft,
            _ => Joint::KneeRight,
        };
        let bent = det::clamp(self.neutral_flexion(world, knee)? / SLACK_KNEE, 0.0, 1.0);
        Some(kn_person_body::limits::range(joint).flexion.get(1)?.value() + BENT * bent)
    }

    /// The flexion of `joint` from the layout's neutral, rad: the child's turn relative to the parent about the
    /// joint's flexion axis.
    #[must_use]
    pub fn neutral_flexion(&self, world: &World, joint: Joint) -> Option<f64> {
        let shank = world.pose(self.body(joint.parent())?)?.rotation;
        let foot = world.pose(self.body(joint.child())?)?.rotation;
        let (sl, fl) = (self.layout.segment(joint.parent())?.rotation, self.layout.segment(joint.child())?.rotation);
        let axis = sl.inverse() * self.layout.joint(joint)?.axis;
        Some(rotation_vector(shank.inverse() * foot * (sl.inverse() * fl).inverse()).dot(axis))
    }

    /// The ankle `joint`'s medio-lateral axis, world, as its shank carries it.
    fn ankle_axis(&self, world: &World, joint: Joint) -> Option<DVec3> {
        let shank = world.pose(self.body(joint.parent())?)?.rotation;
        let sl = self.layout.segment(joint.parent())?.rotation;
        Some(shank * (sl.inverse() * self.layout.joint(joint)?.axis))
    }

    /// The row and its gap that stop `joint` at its dorsiflexion's end, as the ankle stands now.
    fn stop_now(&self, world: &World, joint: Joint) -> Option<(RowSide, DVec3, f64)> {
        let most = self.dorsiflexion_end(world, joint)?;
        let axis = self.ankle_axis(world, joint)?;
        let gap = most - self.dorsiflexion(world, joint)?;
        Some((RowSide::Joint { joint: *self.joints.get(joint.index())?, j: -axis }, axis, gap))
    }

    /// Adds each ankle's stop.
    pub(crate) fn add_stops(&mut self, world: &mut World) {
        for (side, joint) in [Joint::AnkleLeft, Joint::AnkleRight].into_iter().enumerate() {
            let made = self
                .stop_now(world, joint)
                .and_then(|(sides, axis, gap)| world.add_external_row(&[sides], stop(gap)).ok().map(|r| (r, axis)));
            if let Some(slot) = self.stops.get_mut(side) {
                *slot = made;
            }
        }
    }

    /// Orders each ankle's stop from the ankle as it stands: again only when its axis has turned or the gap it carries
    /// has strayed from the ankle's own, as [`crate::hold`] sets the drives.
    pub(crate) fn hold_stops(&mut self, world: &World, orders: &mut Vec<Order>) {
        for (side, joint) in [Joint::AnkleLeft, Joint::AnkleRight].into_iter().enumerate() {
            let (Some(Some((row, last))), Some((sides, axis, gap))) =
                (self.stops.get(side).copied(), self.stop_now(world, joint))
            else {
                continue;
            };
            let carried = world.external_row_position(row).unwrap_or(f64::INFINITY);
            let turned = last.angle_between(axis) > TURN;
            if turned {
                orders.push(Order::Side(row, sides));
            }
            if turned || (carried - gap).abs() > STRAY {
                orders.push(Order::Row(row, stop(gap)));
            }
            if turned && let Some(slot) = self.stops.get_mut(side) {
                *slot = Some((row, axis));
            }
        }
    }
}

/// The stop as a one-sided spring, `gap` from engaging, and a damper once engaged: it pushes the foot down toward
/// plantarflexion, never up. A damper on the way to the stop would brake a fast swing of the shank long before it
/// reached the end of the range.
fn stop(gap: f64) -> ExternalKind {
    let damping = if gap <= 0.0 { DAMPING } else { 0.0 };
    ExternalKind::Compliant { stiffness: STIFFNESS, damping, position: gap, least: 0.0, most: f64::INFINITY }
}
