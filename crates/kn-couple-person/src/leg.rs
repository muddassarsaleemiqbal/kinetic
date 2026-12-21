//! A leg as two links in its own sagittal plane: where the hip and knee must flex to put the ankle at a point.
//!
//! The thigh and shank hang straight down from the hip at rest (`kn-person-body`'s layout), so in the pelvis's frame
//! the leg's plane is spanned by the rest leg's direction (down) and the forward axis, and the hip's flexion turns the
//! thigh from down toward forward. Given the ankle's place relative to the hip in that plane, at a distance `r` and an
//! angle `φ` from down, the law of cosines gives the knee's bend `β = π − acos((L₁² + L₂² − r²) / (2 L₁ L₂))` and the
//! hip's flexion `φ + acos((L₁² + r² − L₂²) / (2 L₁ r))`, with the knee ahead of the line from hip to ankle, as a
//! human knee bends (Craig, *Introduction to Robotics*, 3rd ed., 2005, §4.4, the planar two-link arm). The ankle's
//! sideways part is reached by turning that plane about the forward axis through the hip first (the hip's abduction,
//! `atan2(lateral, down)`), so the ankle lies in it; the leg's own twist is left at rest.

use kn_math::{DQuat, DVec3, det};
use kn_person_body::{Joint, Segment};
use kn_physics::World;

use crate::rig::Person;

/// The shortest reach the solution is asked for, as a share of the leg's length: a knee bent past this is out of
/// a swing's way.
const SHORTEST: f64 = 0.45;
/// The most the hip is turned out or in to reach the ankle's sideways place, rad: 30° (estimate,
/// `docs/decisions.md` §361).
const WIDEST: f64 = 0.52;
/// How far short of the leg's full length the reach is held, m, so the knee never locks straight in the solution.
const SLACK: f64 = 1e-3;

/// One side's leg joints.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Leg {
    pub(crate) hip: Joint,
    pub(crate) knee: Joint,
    pub(crate) ankle: Joint,
    pub(crate) foot: Segment,
}

impl Leg {
    /// Side 0 is the left, 1 the right.
    pub(crate) const fn of(side: usize) -> Self {
        if side == 0 {
            Self { hip: Joint::HipLeft, knee: Joint::KneeLeft, ankle: Joint::AnkleLeft, foot: Segment::FootLeft }
        } else {
            Self { hip: Joint::HipRight, knee: Joint::KneeRight, ankle: Joint::AnkleRight, foot: Segment::FootRight }
        }
    }
}

/// The hip's and the knee's flexion that put an ankle at a point, rad.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Bend {
    pub(crate) hip: f64,
    pub(crate) knee: f64,
    /// The leg's plane turned about the forward axis, from down toward `forward × down` in the pelvis's frame, rad.
    pub(crate) out: f64,
}

impl Person {
    /// The leg's thigh and shank lengths, hip to knee and knee to ankle, m.
    pub(crate) fn leg_lengths(&self, leg: Leg) -> Option<(f64, f64)> {
        let hip = self.layout.joint(leg.hip)?.anchor;
        let knee = self.layout.joint(leg.knee)?.anchor;
        let ankle = self.layout.joint(leg.ankle)?.anchor;
        Some(((knee - hip).length(), (ankle - knee).length()))
    }

    /// The flexions that put `leg`'s ankle at `ankle` (world), from the hip where it stands now, in the frame of the
    /// pelvis standing upright (as it spawned): the leg is placed in the world, whatever the pelvis's own tilt or turn,
    /// which [`Self::bend_offsets`] takes out.
    pub(crate) fn bend_to(&self, world: &World, leg: Leg, ankle: DVec3) -> Option<Bend> {
        self.bend_between(leg, self.anchor(world, leg.hip)?, ankle)
    }

    /// The flexions that put `leg`'s ankle at `ankle` from its hip at `hip` (both world), in the frame of the pelvis
    /// standing upright.
    pub(crate) fn bend_between(&self, leg: Leg, hip: DVec3, ankle: DVec3) -> Option<Bend> {
        let (l1, l2) = self.leg_lengths(leg)?;
        let rest = self.layout.segment(Segment::Pelvis)?.rotation;
        // The rest leg's down and the forward axis, in the pelvis's frame.
        let (down, forward) = (rest.inverse() * DVec3::NEG_Y, rest.inverse() * DVec3::X);
        let d = self.upright.inverse() * (ankle - hip);
        let side = forward.cross(down);
        let out = det::clamp(det::atan2(d.dot(side), d.dot(down)), -WIDEST, WIDEST);
        let (u, w) = (d.dot(down) * det::cos(out) + d.dot(side) * det::sin(out), d.dot(forward));
        let r = det::clamp(det::hypot(u, w), SHORTEST * (l1 + l2), l1 + l2 - SLACK);
        let phi = det::atan2(w, u);
        let at_hip = det::acos(det::clamp((l1 * l1 + r * r - l2 * l2) / (2.0 * l1 * r), -1.0, 1.0));
        let at_knee = det::acos(det::clamp((l1 * l1 + l2 * l2 - r * r) / (2.0 * l1 * l2), -1.0, 1.0));
        Some(Bend { hip: phi + at_hip, knee: core::f64::consts::PI - at_knee, out })
    }

    /// The joint offsets for `bend`: the hip's about its flexion axis (turning the thigh forward) and then about the
    /// forward axis (turning the leg's plane out), from the upright pelvis, the knee's about
    /// its own (turning the shank back), each in its parent's frame, signed by the layout so either sign of axis
    /// works.
    pub(crate) fn bend_offsets(&self, world: &World, leg: Leg, bend: Bend) -> Option<(DQuat, DQuat)> {
        let now = world.pose(self.body(Segment::Pelvis)?)?.rotation;
        self.bend_offsets_from(leg, bend, now)
    }

    /// [`Self::bend_offsets`] for the pelvis at the world rotation `pelvis`: with the pelvis upright the offsets are
    /// the bend alone, so the drives hold the legs to the pelvis whatever it does.
    pub(crate) fn bend_offsets_from(&self, leg: Leg, bend: Bend, pelvis_now: DQuat) -> Option<(DQuat, DQuat)> {
        let hip_axis = self.axes.get(leg.hip.index())?.first().copied()?;
        let knee_axis = self.axes.get(leg.knee.index())?.first().copied()?;
        let pelvis = self.layout.segment(Segment::Pelvis)?.rotation;
        let thigh = self.layout.segment(leg.hip.child())?.rotation;
        // The sign that turns the parent's rest down toward its forward (the hip) or back (the knee).
        let turns = |axis: DVec3, rest: DQuat, toward: f64| {
            let (down, forward) = (rest.inverse() * DVec3::NEG_Y, rest.inverse() * DVec3::X);
            if axis.cross(down).dot(forward) * toward >= 0.0 { 1.0 } else { -1.0 }
        };
        let forward = pelvis.inverse() * DVec3::X;
        // Bent from the upright pelvis, the thigh is `upright · bent · rest`; the drive's target is
        // `R_pelvis · offset · rest`, so the offset carries the pelvis's turn from upright back out.
        let hip = pelvis_now.inverse()
            * self.upright
            * DQuat::from_axis_angle(forward, bend.out)
            * DQuat::from_axis_angle(hip_axis, bend.hip * turns(hip_axis, pelvis, 1.0));
        let knee = DQuat::from_axis_angle(knee_axis, bend.knee * turns(knee_axis, thigh, -1.0));
        Some((hip, knee))
    }

    /// The knee offset that bends `leg`'s knee by `bend` rad, the shank turning back.
    pub(crate) fn knee_offset(&self, leg: Leg, bend: f64) -> Option<DQuat> {
        let axis = self.axes.get(leg.knee.index())?.first().copied()?;
        let thigh = self.layout.segment(leg.hip.child())?.rotation;
        let (down, forward) = (thigh.inverse() * DVec3::NEG_Y, thigh.inverse() * DVec3::X);
        let sign = if axis.cross(down).dot(forward) <= 0.0 { 1.0 } else { -1.0 };
        Some(DQuat::from_axis_angle(axis, bend * sign))
    }

    /// How far below its straight height `leg`'s hip must come for the ankle to reach `ankle` (world) from the hip
    /// `hip` (world), m: none while the leg's length reaches it.
    pub(crate) fn shortfall(&self, leg: Leg, hip: DVec3, ankle: DVec3) -> f64 {
        let Some((l1, l2)) = self.leg_lengths(leg) else { return 0.0 };
        let reach = l1 + l2 - SLACK;
        let d = ankle - hip;
        let across = det::hypot(d.x, d.z);
        if across >= reach {
            return 0.0;
        }
        det::max(-d.y - det::sqrt(reach * reach - across * across), 0.0)
    }

    /// The knee bend that brings `leg`'s ankle `lower` m nearer its hip than straight, rad (the law of cosines).
    pub(crate) fn bend_for(&self, leg: Leg, lower: f64) -> f64 {
        let Some((l1, l2)) = self.leg_lengths(leg) else { return 0.0 };
        let r = det::clamp(l1 + l2 - lower, SHORTEST * (l1 + l2), l1 + l2);
        core::f64::consts::PI - det::acos(det::clamp((l1 * l1 + l2 * l2 - r * r) / (2.0 * l1 * l2), -1.0, 1.0))
    }

    /// The ankle's offset that sets `leg`'s foot at the world rotation `foot` with the pelvis at `pelvis` and the hip's
    /// and knee's offsets `hip` and `knee`: the shank where those put it, not where it stands now.
    pub(crate) fn foot_offset_from(
        &self,
        leg: Leg,
        pelvis: DQuat,
        hip: DQuat,
        knee: DQuat,
        foot: DQuat,
    ) -> Option<DQuat> {
        let thigh = pelvis * hip * *self.rest.get(leg.hip.index())?;
        let shank = thigh * knee * *self.rest.get(leg.knee.index())?;
        Some(shank.inverse() * foot * self.rest.get(leg.ankle.index())?.inverse())
    }

    /// The ankle's offset that sets `leg`'s foot at the world rotation `foot`, with its shank as it stands now.
    pub(crate) fn foot_offset(&self, world: &World, leg: Leg, foot: DQuat) -> Option<DQuat> {
        let shank = world.pose(self.body(leg.knee.child())?)?;
        let rest = *self.rest.get(leg.ankle.index())?;
        Some(shank.rotation.inverse() * foot * rest.inverse())
    }
}
