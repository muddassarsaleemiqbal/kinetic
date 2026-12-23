//! The hands on real controls (`person-motion-interaction.md` §2.2, §3.3): an arm reaching a grip by
//! `kn-person-interact`'s reach, and a grasp holding the hand to the control through bounded rows.
//!
//! - **Reaching.** The arm's seven joints are set to `kn-person-interact`'s solution for the grip (the torso leaning
//!   past the arm's reach), each joint's drive offset taken from the solved segments' rotations from their rest:
//!   `offset = R_p,spawn⁻¹ · (P⁻¹ C) · R_p,spawn`, `P` and `C` the parent's and child's rotations from rest in the
//!   body's frame. The drives then carry the hand there at their strength. Reaching free, they leave it 13–21 mm off
//!   (the body sways under the arm, and the drives' springs give under what the static torques miss), so a free hand's
//!   grip is moved by its miss, now and integrated: a task-space proportional and integral loop on the hand's place,
//!   as a reach is corrected by sight (`docs/decisions.md` §430). A hand on a control is held to it by the grasp.
//! - **Never through a wall** (`docs/fidelity.md`, #147). A reach is refused where something the hand would touch stands
//!   both in the straight way from the shoulder to the grip and in the arm as it is solved: a wall, a door, the vehicle
//!   between. Clear one way, it may be reached past or over. A grasp or a press is refused with anything between the
//!   hand and the control.
//! - **Grasping.** Three two-sided spring rows along the world's axes hold the palm's grip point to the control's
//!   point, stiff and critically damped, each capped: the hand gives at most its cap along each axis, and past it the
//!   grip slides (a seized lever is pulled at the hand's limit and no harder, never broken). Their reaction is on
//!   the hand, so what the hand does to the control the control does to the person.
//! - **Pressing.** A fingertip on a button is one row along the press, pushing only: the hand pushes the button in as
//!   far as it goes past the button's face, at most its cap, and pulls nothing back (§430).

use kn_math::{DQuat, DVec3, det};
use kn_person_body::skeleton::Side;
use kn_person_body::{Joint, Segment};
use kn_person_interact::reach::{Grip, Reached, Torso, reach};
use kn_person_motion::limb::{Limb, Refusal};
use kn_physics::{BodyId, ExternalKind, ExternalRowId, RowSide, World};
use kn_units::Radians;

use crate::hold::Posture;
use crate::rig::{Person, SpawnError};

/// A grasp's stiffness along each axis, N/m (estimate, `docs/decisions.md` §420): a hand's grip on a bar a few
/// millimetres under a hundred newtons.
const STIFFNESS: f64 = 4.0e4;
/// Its damping, N·s/m: about critical on the hand's mass.
const DAMPING: f64 = 4.0e2;
/// How fast a reach's trim takes up the hand's miss, 1/s (estimate, §430).
const TRIM_RATE: f64 = 4.0;
/// How near its grip a hand must be before its miss is taken into the trim, m (estimate, §430).
const TRIM_NEAR: f64 = 0.03;
/// How far past its grip a hand near it is aimed, over its miss (estimate, §430).
const AIM_GAIN: f64 = 2.0;
/// The most a reach is trimmed, m (estimate, §430).
const TRIM_MOST: f64 = 0.05;
/// A grip moved further than this in a step is a new reach, and its trim starts again, m (estimate, §430).
const NEW_REACH: f64 = 0.05;

/// How near its grip a hand is there already, m: its way needs no looking at (estimate, #147).
const THERE: f64 = 0.05;
/// How thick an arm's way is taken as, its radius, m: a wrist's (estimate, #147).
const ARM: f64 = 0.03;
/// How far short of the grip the way to it is looked along, m: the hand's own length, which closes round the control.
const HAND: f64 = 0.1;

/// A hand holding a control.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Grasp {
    /// The rows along world x, y and z.
    pub rows: [ExternalRowId; 3],
    /// The hand.
    pub hand: BodyId,
    /// The control.
    pub control: BodyId,
    /// The grip point in the hand's frame.
    pub on_hand: DVec3,
    /// The held point in the control's frame.
    pub on_control: DVec3,
}

/// The arm's joints and segments on a side: shoulder, elbow and wrist; torso, upper arm, forearm and hand.
pub(crate) fn arm_of(side: Side) -> ([Joint; 3], [Segment; 4]) {
    match side {
        Side::Right => (
            [Joint::ShoulderRight, Joint::ElbowRight, Joint::WristRight],
            [Segment::Torso, Segment::UpperArmRight, Segment::ForearmRight, Segment::HandRight],
        ),
        Side::Left => (
            [Joint::ShoulderLeft, Joint::ElbowLeft, Joint::WristLeft],
            [Segment::Torso, Segment::UpperArmLeft, Segment::ForearmLeft, Segment::HandLeft],
        ),
    }
}

/// Sets the `side` arm's joint `offsets` to `reached`, each segment's rotation standing upright facing +x from `facing`.
pub(crate) fn put_arm(
    side: Side,
    reached: &Reached,
    facing: impl Fn(Segment) -> Option<DQuat>,
    offsets: &mut [DQuat; 14],
) {
    let (joints, segments) = arm_of(side);
    let rotations = [DQuat::IDENTITY, reached.arm.upper, reached.arm.lower, reached.arm.end_rotation];
    for (k, joint) in joints.iter().enumerate() {
        let (Some(parent), Some(p), Some(c)) =
            (segments.get(k), rotations.get(k).copied(), rotations.get(k + 1).copied())
        else {
            continue;
        };
        let Some(spawn) = facing(*parent) else { continue };
        if let Some(o) = offsets.get_mut(joint.index()) {
            *o = spawn.inverse() * (p.inverse() * c) * spawn;
        }
    }
}

impl Person {
    /// `segment`'s rotation with the body standing upright facing +x, the pose the arms' angles are measured from: its
    /// rest where the person faces, turned back (`docs/decisions.md` §635).
    pub(crate) fn facing_x(&self, segment: Segment) -> Option<DQuat> {
        Some(self.turned().inverse() * *self.spawned.get(segment.index())?)
    }

    /// The turn about up from facing +x to the way the person faces.
    pub(crate) fn turned(&self) -> DQuat {
        let f = self.facing();
        DQuat::from_rotation_y(det::atan2(-f.z, f.x))
    }

    /// The palm's grip point on `side`, world.
    #[must_use]
    pub fn grip_point(&self, world: &World, side: Side) -> Option<DVec3> {
        let (joints, segments) = arm_of(side);
        let [_, _, wrist] = joints;
        let [.., hand] = segments;
        let pose = world.pose(self.body(hand)?)?;
        let at = self.anchor(world, wrist)?;
        let rest = self.facing_x(hand)?;
        let tip = Limb::arm(&self.layout).tip_of(side);
        Some(at + pose.rotation * (rest.inverse() * tip))
    }

    /// The torso the `side` arm reaches from, as `kn-person-interact` takes it: its rotation from standing upright
    /// facing +x, the lumbar joint and the shoulder, world.
    #[must_use]
    pub fn torso(&self, world: &World, side: Side) -> Option<Torso> {
        let (joints, _) = arm_of(side);
        let [shoulder, ..] = joints;
        let now = world.pose(self.body(Segment::Torso)?)?.rotation;
        Some(Torso {
            rotation: now * self.facing_x(Segment::Torso)?.inverse(),
            lumbar: self.anchor(world, Joint::Lumbar)?,
            shoulder: self.anchor(world, shoulder)?,
        })
    }

    /// Sets the `side` arm's joints in `posture` to reach `grip` (world), leaning the torso by at most `most_lean`
    /// rad past the arm's reach: for a hand on a control, which the grasp holds to it.
    ///
    /// # Errors
    ///
    /// A grip out of reach, too near, past the arm's ranges or behind something solid: the posture is left as it was.
    pub fn reach_posture(
        &self,
        world: &World,
        side: Side,
        grip: &Grip,
        most_lean: Radians,
        posture: &mut Posture,
    ) -> Result<Reached, Refusal> {
        let torso = self.torso(world, side).ok_or(Refusal::Limits { excess: Radians::new(f64::INFINITY) })?;
        let arm = Limb::arm(&self.layout);
        let reached = reach(&arm, side, &torso, grip, most_lean)?;
        if self.behind(world, side, &torso, grip, &reached) {
            return Err(Refusal::Blocked);
        }
        self.set_arm(side, &reached, posture);
        Ok(reached)
    }

    /// Whether something the `side` hand would touch stands between the shoulder and `grip`, both straight to it and
    /// along the arm as `reached` has it. A hand at its grip already is not asked.
    pub(crate) fn behind(&self, world: &World, side: Side, torso: &Torso, grip: &Grip, reached: &Reached) -> bool {
        let (_, [.., hand]) = arm_of(side);
        let (Some(hand), Some(now)) = (self.body(hand), self.grip_point(world, side)) else { return false };
        if (now - grip.point).length() <= THERE {
            return false;
        }
        let blocked = |from: DVec3, to: DVec3| {
            world.first_between(hand, (from, to), kn_units::Meters::new(ARM), &self.bodies).is_some()
        };
        let shoulder = torso.lumbar + reached.lean * (torso.shoulder - torso.lumbar);
        let way = grip.point - shoulder;
        let short = grip.point - way.normalize_or_zero() * HAND.min(way.length());
        if !blocked(shoulder, short) {
            return false;
        }
        let out = reached.lean * torso.rotation;
        let (elbow, wrist) = (shoulder + out * reached.arm.middle_point, shoulder + out * reached.arm.end_point);
        blocked(shoulder, elbow) || blocked(elbow, wrist)
    }

    /// [`Self::reach_posture`] for a hand reaching free (nothing holds it to its grip): once the hand is within
    /// [`TRIM_NEAR`] of it, the grip the arm is solved for is moved by the hand's miss, [`AIM_GAIN`] of the miss now and
    /// the miss integrated at [`TRIM_RATE`] (each part at most [`TRIM_MOST`]), and the integral moved on by a step of the
    /// world. A grip moved more than [`NEW_REACH`] since the last step starts the integral again.
    ///
    /// # Errors
    ///
    /// As [`Self::reach_posture`]; the trim is dropped.
    pub fn free_reach_posture(
        &mut self,
        world: &World,
        side: Side,
        grip: &Grip,
        most_lean: Radians,
        posture: &mut Posture,
    ) -> Result<Reached, Refusal> {
        let aimed = self.trimmed(world, side, grip);
        let reached = self.reach_posture(world, side, &aimed, most_lean, posture);
        if reached.is_err()
            && let Some(slot) = self.reach_trim.get_mut(usize::from(side == Side::Right))
        {
            slot.0 = DVec3::ZERO;
        }
        reached
    }

    /// `grip` moved by the free `side` hand's miss, now and as it has added up ([`Self::free_reach_posture`]), which is moved on by a step of the world.
    pub(crate) fn trimmed(&mut self, world: &World, side: Side, grip: &Grip) -> Grip {
        let i = usize::from(side == Side::Right);
        let (trim, last) = self.reach_trim.get(i).copied().unwrap_or((DVec3::ZERO, None));
        let trim = if last.is_some_and(|l| (l - grip.point).length() <= NEW_REACH) { trim } else { DVec3::ZERO };
        let dt = world.settings().step.value();
        // Only a hand near its grip trims, so the way there (a hand still swinging up from the side) is not wound into
        // the trim and overshot.
        let trim = match self.grip_point(world, side) {
            Some(tip) if (grip.point - tip).length() < TRIM_NEAR => {
                (trim + (grip.point - tip) * (TRIM_RATE * dt)).clamp_length_max(TRIM_MOST)
            }
            _ => trim,
        };
        // And aimed past the grip by the miss now, [`AIM_GAIN`] of it, so the hand is drawn in faster than the arm's
        // drives alone bring it.
        let now = match self.grip_point(world, side) {
            Some(tip) if (grip.point - tip).length() < TRIM_NEAR => (grip.point - tip) * AIM_GAIN,
            _ => DVec3::ZERO,
        };
        let aimed = Grip { point: grip.point + trim + now.clamp_length_max(TRIM_MOST), ..*grip };
        if let Some(slot) = self.reach_trim.get_mut(i) {
            *slot = (trim, Some(grip.point));
        }
        aimed
    }

    /// Sets the `side` arm's joints, and the lumbar's lean, in `posture` to `reached`.
    pub(crate) fn set_arm(&self, side: Side, reached: &Reached, posture: &mut Posture) {
        put_arm(side, reached, |s| self.facing_x(s), &mut posture.offsets);
        if reached.lean != DQuat::IDENTITY
            && let (Some(spawn), Some(o)) =
                (self.spawned.get(Segment::Pelvis.index()).copied(), posture.offsets.get_mut(Joint::Lumbar.index()))
        {
            *o = spawn.inverse() * reached.lean * spawn;
        }
    }

    /// Whether something the `hand` at `from` would touch, but for `control`, stands between it and the point `at`.
    fn walled(&self, world: &World, hand: BodyId, control: BodyId, (from, at): (DVec3, DVec3)) -> bool {
        let mut own = self.bodies.to_vec();
        own.push(control);
        world.first_between(hand, (from, at), kn_units::Meters::new(0.0), &own).is_some()
    }

    /// Grasps `control` at the world point `at` with the `side` hand, each world axis's row capped at `caps` (N).
    ///
    /// # Errors
    ///
    /// A hand or control the world does not have, or something solid between the two.
    pub fn grasp(
        &self,
        world: &mut World,
        side: Side,
        control: BodyId,
        at: DVec3,
        caps: [f64; 3],
    ) -> Result<Grasp, SpawnError> {
        let (_, [.., hand]) = arm_of(side);
        let hand = self.body(hand).ok_or(SpawnError::Body)?;
        let grip = self.grip_point(world, side).ok_or(SpawnError::Body)?;
        if self.walled(world, hand, control, (grip, at)) {
            return Err(SpawnError::Blocked);
        }
        held(world, (hand, grip), (control, at), caps)
    }
}

/// Holds the world point `point` on `body` to the world point `at` on `control` by three capped rows along the world's
/// axes, each starting from the points' offset now: a hand's grasp, or a foot's hold on a rung ([`crate::climb`]).
///
/// # Errors
///
/// A body the world does not have.
pub(crate) fn held(
    world: &mut World,
    (body, point): (BodyId, DVec3),
    (control, at): (BodyId, DVec3),
    caps: [f64; 3],
) -> Result<Grasp, SpawnError> {
    let (ph, pc) = (world.pose(body).ok_or(SpawnError::Body)?, world.pose(control).ok_or(SpawnError::Body)?);
    let mut rows = Vec::with_capacity(3);
    for (axis, cap) in [DVec3::X, DVec3::Y, DVec3::Z].into_iter().zip(caps) {
        let sides = [
            RowSide::Body { body, force: axis, point, moment: DVec3::ZERO },
            RowSide::Body { body: control, force: -axis, point: at, moment: DVec3::ZERO },
        ];
        let kind = ExternalKind::Compliant {
            stiffness: STIFFNESS,
            damping: DAMPING,
            position: (point - at).dot(axis),
            least: -cap,
            most: cap,
        };
        rows.push(world.add_external_row(&sides, kind).map_err(|_| SpawnError::Joint)?);
    }
    let rows: [ExternalRowId; 3] = rows.try_into().map_err(|_| SpawnError::Joint)?;
    Ok(Grasp {
        rows,
        hand: body,
        control,
        on_hand: ph.inverse().transform_point(point),
        on_control: pc.inverse().transform_point(at),
    })
}

/// A fingertip pressing a control.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Press {
    /// The row along the press.
    pub row: ExternalRowId,
    /// The hand.
    pub hand: BodyId,
    /// The control.
    pub control: BodyId,
    /// The fingertip in the hand's frame.
    pub on_hand: DVec3,
    /// The pressed face's point in the control's frame.
    pub on_control: DVec3,
    /// The press's direction, into the control, world.
    pub into: DVec3,
}

impl Person {
    /// Puts the `side` hand's fingertip (its grip point) to `control`'s face at the world point `at`, pressing along
    /// `into` (a unit vector into the control) with at most `cap` N; it pushes only once the fingertip is past the face.
    ///
    /// # Errors
    ///
    /// A hand or control the world does not have, or something solid between the two.
    pub fn press(
        &self,
        world: &mut World,
        side: Side,
        control: BodyId,
        at: DVec3,
        (into, cap): (DVec3, f64),
    ) -> Result<Press, SpawnError> {
        let (_, [.., hand]) = arm_of(side);
        let hand = self.body(hand).ok_or(SpawnError::Body)?;
        let tip = self.grip_point(world, side).ok_or(SpawnError::Body)?;
        let (ph, pc) = (world.pose(hand).ok_or(SpawnError::Body)?, world.pose(control).ok_or(SpawnError::Body)?);
        if self.walled(world, hand, control, (tip, at)) {
            return Err(SpawnError::Blocked);
        }
        let into = into.normalize_or(DVec3::X);
        // The row's force pushes the hand back out (−into) and the control in; it is the spring's on the fingertip's
        // depth past the face, and never pulls.
        let sides = [
            RowSide::Body { body: hand, force: -into, point: tip, moment: DVec3::ZERO },
            RowSide::Body { body: control, force: into, point: at, moment: DVec3::ZERO },
        ];
        let kind = ExternalKind::Compliant {
            stiffness: STIFFNESS,
            damping: DAMPING,
            position: (at - tip).dot(into),
            least: 0.0,
            most: cap,
        };
        let row = world.add_external_row(&sides, kind).map_err(|_| SpawnError::Joint)?;
        Ok(Press {
            row,
            hand,
            control,
            on_hand: ph.inverse().transform_point(tip),
            on_control: pc.inverse().transform_point(at),
            into,
        })
    }
}

impl Press {
    /// How far the fingertip stands from the pressed point, m.
    #[must_use]
    pub fn miss(&self, world: &World) -> f64 {
        match (world.pose(self.hand), world.pose(self.control)) {
            (Some(h), Some(c)) => (h.transform_point(self.on_hand) - c.transform_point(self.on_control)).length(),
            _ => f64::INFINITY,
        }
    }

    /// The fingertip's push on the control, N.
    #[must_use]
    pub fn force(&self, world: &World) -> f64 {
        world.external_row_force(self.row).unwrap_or(0.0)
    }

    /// The press's reaction on the hand, at the fingertip, world: what the hand's drives must hold
    /// ([`crate::hold::Posture::hands`]).
    #[must_use]
    pub fn load(&self, world: &World) -> Option<(DVec3, DVec3)> {
        let at = world.pose(self.hand)?.transform_point(self.on_hand);
        Some((at, -self.into * self.force(world)))
    }

    /// Takes the finger away.
    pub fn release(&self, world: &mut World) {
        world.remove_external_row(self.row);
    }
}

impl Grasp {
    /// How far the grip point has slid from the held point, m.
    #[must_use]
    pub fn slip(&self, world: &World) -> f64 {
        match (world.pose(self.hand), world.pose(self.control)) {
            (Some(h), Some(c)) => (h.transform_point(self.on_hand) - c.transform_point(self.on_control)).length(),
            _ => f64::INFINITY,
        }
    }

    /// The rows' forces on the hand, world, N.
    #[must_use]
    pub fn force(&self, world: &World) -> DVec3 {
        let [x, y, z] = self.rows.map(|r| world.external_row_force(r).unwrap_or(0.0));
        DVec3::new(x, y, z)
    }

    /// A carried weight's share `weight` (N) on the hand at its grip point, world, for the drives' static torques
    /// ([`crate::hold::Posture::hands`]): the weight the carrier knows it holds, not the rows' force this step, which
    /// fed back into the drives pushed the load away (`docs/decisions.md` §420).
    #[must_use]
    pub fn load(&self, world: &World, weight: f64) -> Option<(DVec3, DVec3)> {
        let at = world.pose(self.hand)?.transform_point(self.on_hand);
        Some((at, DVec3::NEG_Y * weight))
    }

    /// Lets go.
    pub fn release(&self, world: &mut World) {
        for r in self.rows {
            world.remove_external_row(r);
        }
    }
}
