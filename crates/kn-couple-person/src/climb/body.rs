//! The body's shape on a ladder (`docs/decisions.md` §447).
//!
//! - **One place.** The hips' middle hangs [`HANG`] out from the rungs' line, [`STRAIGHT`] of a leg's length over the
//!   lower holding foot (its target rising at most [`RISE`]), the pelvis upright and the torso leaned back
//!   [`LEAN_BACK`]. Every holding limb is solved from that place, so the arms and legs ask for one shape of the body.
//! - **Legs.** A holding leg is solved from where its hip should be and held to the pelvis as if the pelvis stood
//!   upright, its ankle held to the shank that solution gives: the legs and feet then turn the body back to its place.
//!   Held to the world instead, they followed the body as it turned about the rungs (0.6 rad of yaw, then a full
//!   turn). A foot stays level unless its leg cannot reach it so, and then stands on its toes.
//! - **Arms.** A holding arm reaches its rung from the torso in its place, at the height the body has (the legs lift
//!   it), on the bearing gains ([`crate::Gain::bearing`]): it carries the body, not the arm alone.
//! - **Statics.** The holding feet share the weight at their rungs; the hands pull the body to the ladder by
//!   `(W d + F h_F) / h_H`, `d` the centre of mass out from the rungs and `h_H` the hands over the feet, read from the
//!   bodies. Both go to the drives' static torques.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::G;
use kn_person_body::skeleton::Side;
use kn_person_body::{Joint, Segment};
use kn_person_interact::reach::{Grip, Torso, reach};
use kn_person_motion::limb::{Limb, Refusal};
use kn_physics::World;
use kn_units::Radians;

use super::{Climbing, side_of};
use crate::hands::arm_of;
use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::statics::Support;

/// How far the hips hang out from the rungs' line, m (estimate, §447; the reduced climber's centre of mass hangs 0.25 m).
const HANG: f64 = 0.15;
/// How far the torso leans back from upright, away from the ladder, rad (estimate, §447): the shoulders farther from
/// the rungs than the hips, so the arms reach the rungs without folding past their range.
const LEAN_BACK: f64 = 0.25;
/// The hips' distance from the feet, over the leg's length (estimate, §447).
const STRAIGHT: f64 = 0.95;
/// The fastest the hips' target rises, m/s (estimate, §447).
const RISE: f64 = 0.6;
/// How far toward a point out of reach the hand is reached, over the arm's reach.
const REACH_MOST: f64 = 0.97;
/// How far a critically damped drive trails a target that moves steadily, s: `2 / ω` at the arms' bearing gains'
/// 2.5 Hz (§447, §584).
const LAG: f64 = 2.0 / (2.5 * core::f64::consts::TAU);
/// A gust's height over the feet, m: the reduced climber's.
const GUST_HEIGHT: f64 = 1.0;

impl Person {
    /// The arms' joints: a holding arm reaching its rung from the torso in its place, a moving one following its path
    /// from the torso as it is, each on the bearing gains while it holds; and the trunk leaned back [`LEAN_BACK`].
    pub(super) fn climbing_arms(
        &mut self,
        world: &World,
        climb: &mut Climbing,
        points: &[Option<DVec3>; 4],
        posture: &mut Posture,
    ) {
        // The arms hold the body to the ladder and upright, at the height it has: the legs lift it. While it rises the
        // height is read [`LAG`] ahead, or the arms, trailing, push the hands up off their rungs (§584).
        let rising = self.centre_of_mass(world).1.y;
        if let Some(frame) = self
            .climbing_frame(world, climb)
            .map(|f| Frame { should: DVec3 { y: f.now.y + LAG * rising, ..f.should }, ..f })
        {
            for limb in [0, 2] {
                if let Some(point) = points.get(limb).copied().flatten() {
                    let holding = climb.law.holds.get(limb).copied().flatten().is_some();
                    let side = side_of(limb);
                    if let Some(b) = posture.bearing.get_mut(usize::from(side == Side::Right)) {
                        *b = holding;
                    }
                    let toward = climb.ladder.toward;
                    // A moving hand reaches from the torso as it is; one it cannot reach so from the torso in its
                    // place; and one it cannot reach either way keeps the arm it last had, rather than dropping it.
                    let r = if holding {
                        self.reach_rung(world, side, point, &frame, toward, posture)
                    } else {
                        self.reach_free(world, side, point, toward, posture)
                            .or_else(|_| self.reach_rung(world, side, point, &frame, toward, posture))
                    };
                    let (joints, _) = arm_of(side);
                    let i = usize::from(side == Side::Right);
                    for (k, joint) in joints.iter().enumerate() {
                        let (Some(o), Some(last)) =
                            (posture.offsets.get_mut(joint.index()), climb.arms.get_mut(i).and_then(|a| a.get_mut(k)))
                        else {
                            continue;
                        };
                        if r.is_ok() {
                            *last = *o;
                        } else {
                            *o = *last;
                        }
                    }
                }
            }
        }
        if let Some(o) = posture.offsets.get_mut(Joint::Lumbar.index()) {
            *o = self.lean_back_offset(DQuat::from_axis_angle(climb.ladder.right(), LEAN_BACK));
        }
    }
}

/// The hand's rotations from its rest tried on a rung, in turn: the fingers turned from down to `toward` and the palm
/// rolled from facing the body's middle toward facing down by 0°, 45° and 90°, then the fingers tipped up 30° and 60°
/// from `toward` the same ways.
pub(super) fn hands(side: Side, toward: DVec3) -> impl Iterator<Item = DQuat> {
    let across = toward.cross(DVec3::Y).normalize_or(DVec3::Z);
    let sign = if side == Side::Right { -1.0 } else { 1.0 };
    [0.0_f64, 30.0, 60.0, 90.0, -30.0].into_iter().flat_map(move |tip| {
        let fingers = DQuat::from_axis_angle(across, tip.to_radians()) * toward;
        let forward = DQuat::from_rotation_arc(DVec3::NEG_Y, fingers);
        [0.0_f64, 45.0, 90.0, 135.0, -45.0]
            .into_iter()
            .map(move |roll| DQuat::from_axis_angle(fingers, sign * roll.to_radians()) * forward)
    })
}

impl Person {
    /// Sets the `side` arm in `posture` to reach `point` on a rung from the torso in its place, trying the hand's
    /// rotations in turn ([`hands`]); a point out of reach is reached toward as far as the arm goes.
    fn reach_rung(
        &self,
        world: &World,
        side: Side,
        point: DVec3,
        frame: &Frame,
        toward: DVec3,
        posture: &mut Posture,
    ) -> Result<(), Refusal> {
        let mut last = Refusal::Limits { excess: Radians::new(f64::INFINITY) };
        let torso = self.placed_torso(world, side, frame).ok_or(last)?;
        let arm = Limb::arm(&self.layout);
        let most = REACH_MOST * arm.reach();
        for point in [point, torso.shoulder + (point - torso.shoulder).clamp_length_max(most)] {
            for hand in hands(side, toward) {
                match reach(&arm, side, &torso, &Grip { point, hand }, Radians::new(0.0)) {
                    Ok(reached) => {
                        self.set_arm(side, &reached, posture);
                        return Ok(());
                    }
                    Err(e) => last = e,
                }
            }
        }
        Err(last)
    }
}

impl Person {
    /// Sets the `side` arm in `posture` to reach `point` free, from the torso as it is (a moving hand does not hold
    /// the body, so it follows the body where it is), trying the hand's rotations in turn; a point out of reach is
    /// reached toward as far as the arm goes.
    fn reach_free(
        &mut self,
        world: &World,
        side: Side,
        point: DVec3,
        toward: DVec3,
        posture: &mut Posture,
    ) -> Result<(), Refusal> {
        let mut last = Refusal::Limits { excess: Radians::new(f64::INFINITY) };
        let shoulder = self.torso(world, side).ok_or(last)?.shoulder;
        let most = REACH_MOST * Limb::arm(&self.layout).reach();
        for point in [point, shoulder + (point - shoulder).clamp_length_max(most)] {
            for hand in hands(side, toward) {
                match self.free_reach_posture(world, side, &Grip { point, hand }, Radians::new(0.0), posture) {
                    Ok(_) => return Ok(()),
                    Err(e) => last = e,
                }
            }
        }
        Err(last)
    }
}

/// Where the body should be on the ladder: the hips' middle [`HANG`] out from the rungs' line at the target height,
/// centred across the ladder, the pelvis upright as at the spawn. Every holding limb is solved from this one place, so
/// the arms and legs ask for one shape of the body between the rungs: a body held only at four points pivots freely
/// about its feet, and limbs each solved from where the body is now would follow it as it pivots.
struct Frame {
    /// The hips' middle now, world.
    now: DVec3,
    /// Where it should be, world.
    should: DVec3,
    /// The rotation from the pelvis now to upright.
    turn: DQuat,
    /// The torso's rotation from upright in its place: leaned back [`LEAN_BACK`] from the ladder.
    back: DQuat,
}

impl Frame {
    /// Where a point on the body now should be, the body in its place.
    fn place(&self, point: DVec3) -> DVec3 {
        self.should + self.turn * (point - self.now)
    }
}

impl Person {
    /// The body's place on the ladder ([`Frame`]).
    fn climbing_frame(&self, world: &World, climb: &Climbing) -> Option<Frame> {
        let now = (self.anchor(world, Joint::HipLeft)? + self.anchor(world, Joint::HipRight)?) * 0.5;
        let pelvis = world.pose(self.body(Segment::Pelvis)?)?.rotation;
        let line = climb.ladder.bottom - climb.ladder.toward * HANG;
        let back = DQuat::from_axis_angle(climb.ladder.right(), LEAN_BACK);
        Some(Frame {
            now,
            should: DVec3::new(line.x, climb.height, line.z),
            turn: self.upright * pelvis.inverse(),
            back,
        })
    }

    /// The torso the `side` arm reaches from with the body in its place.
    fn placed_torso(&self, world: &World, side: Side, frame: &Frame) -> Option<Torso> {
        let torso = self.torso(world, side)?;
        let lumbar = frame.place(torso.lumbar);
        let rotation = frame.back * self.turned();
        Some(Torso {
            rotation,
            lumbar,
            shoulder: lumbar + rotation * (torso.rotation.inverse() * (torso.shoulder - torso.lumbar)),
        })
    }

    /// The lumbar's offset that leans the torso back by `back` (world, from upright) from the pelvis upright.
    fn lean_back_offset(&self, back: DQuat) -> DQuat {
        self.upright.inverse() * back * self.upright
    }
}

/// The farthest a holding leg reaches from its hip to its ankle, over its length (estimate, §447).
const TIPTOE_REACH: f64 = 0.98;
/// The most a holding foot stands on its toes, rad: the ankle's 45° of plantarflexion (§415).
const TIPTOE_MOST: f64 = 0.785;

/// The world rotation of a foot whose ball is on `ball` with its ankle `heel` from the ball (the foot's frame): `level`
/// while the ankle is within `reach` of the hip at `hip`, else turned toes down about `across` by the least angle, in
/// 2° steps, that brings it there (people stand on their toes on the lower rung as the body rises).
fn tiptoe(level: DQuat, heel: DVec3, across: DVec3, ball: DVec3, hip: DVec3, reach: f64) -> DQuat {
    let up = |sign: f64| (DQuat::from_axis_angle(across, sign * 0.01) * level * heel).y;
    let sign = if up(1.0) > up(-1.0) { 1.0 } else { -1.0 };
    let mut foot = level;
    for k in 0..=22_u32 {
        let angle = det::min(f64::from(k) * 2.0_f64.to_radians(), TIPTOE_MOST);
        foot = DQuat::from_axis_angle(across, sign * angle) * level;
        if (ball + foot * heel - hip).length() <= reach {
            break;
        }
    }
    foot
}

impl Person {
    /// The legs' joints: a holding leg solved for the hips at their place over the feet, a moving one swinging its foot
    /// along its path; each foot held level.
    pub(super) fn climbing_legs(
        &mut self,
        world: &World,
        climb: &mut Climbing,
        points: &[Option<DVec3>; 4],
        posture: &mut Posture,
    ) {
        let feet = [(3, Leg::of(0)), (1, Leg::of(1))];
        let Some(lift) = self.layout.joint(Joint::AnkleLeft).map(|j| j.anchor.y) else { return };
        let full = self.leg_lengths(Leg::of(0)).map_or(0.0, |(a, b)| a + b);
        let ys: Vec<f64> =
            feet.iter().filter_map(|(limb, _)| points.get(*limb).copied().flatten()).map(|p| p.y).collect();
        if ys.is_empty() {
            return;
        }
        // Over the lower foot: the hips no higher than its leg reaches.
        let feet_y = ys.iter().copied().fold(f64::INFINITY, det::min);
        // The hips STRAIGHT of a leg's length from the ankles, HANG out from the rungs' line; the ankles stand their
        // height over the balls and the balls' way ahead of them back from the rungs.
        let ball_ahead = climb.balls.first().map_or(0.0, |b| b.x);
        let across = det::max(HANG - ball_ahead, 0.0);
        let reach = STRAIGHT * full;
        let target = feet_y + lift + det::sqrt(det::max(reach * reach - across * across, 0.0));
        let most = RISE * world.settings().step.value();
        climb.height += det::clamp(target - climb.height, -most, most);
        let Some(frame) = self.climbing_frame(world, climb) else { return };
        for (limb, leg) in feet {
            let (Some(point), Some(ball), Some(ankle), Some(hip)) = (
                points.get(limb).copied().flatten(),
                self.limb_point(world, climb, limb),
                self.ankle(world, leg.ankle),
                self.anchor(world, leg.hip),
            ) else {
                continue;
            };
            let holding = climb.law.holds.get(limb).copied().flatten().is_some();
            if let Some(slot) = posture.free.get_mut(usize::from(leg.hip == Joint::HipRight)) {
                *slot = !holding;
            }
            let level = self.spawned.get(leg.foot.index()).copied().unwrap_or(DQuat::IDENTITY);
            // A holding leg is solved from where its hip should stand, the body in its place ([`Frame`]), and held
            // to the pelvis as if it stood upright: the legs then turn the pelvis back to its place. Its foot stays
            // level unless the leg cannot reach it so; then it stands on its toes ([`tiptoe`]).
            let (bent, foot) = if holding {
                let at = frame.place(hip);
                let foot = tiptoe(level, climb.heel, climb.ladder.right(), point, at, TIPTOE_REACH * full);
                let aim = point + foot * climb.heel;
                (self.bend_between(leg, at, aim).and_then(|b| self.bend_offsets_from(leg, b, self.upright)), foot)
            } else {
                let aim = point + (ankle - ball);
                (self.bend_to(world, leg, aim).and_then(|b| self.bend_offsets(world, leg, b)), level)
            };
            if let Some((h, k)) = bent {
                if let Some(o) = posture.offsets.get_mut(leg.hip.index()) {
                    *o = h;
                }
                if let Some(o) = posture.offsets.get_mut(leg.knee.index()) {
                    *o = k;
                }
            }
            // A holding foot is held to its shank as the shank would stand with the pelvis upright, so the ankle
            // too turns the leg back to its place; set to the world, it would follow whatever the shank does.
            let ankle = match (holding, bent) {
                (true, Some((h, k))) => self.foot_offset_from(leg, self.upright, h, k, foot),
                _ => self.foot_offset(world, leg, foot),
            };
            if let (Some(o), Some(q)) = (posture.offsets.get_mut(leg.ankle.index()), ankle) {
                *o = q;
            }
        }
    }

    /// The feet's and hands' loads for the drives' static torques: the weight up at each holding foot's ball, the
    /// hands' pull toward the ladder by statics about the feet.
    pub(super) fn climbing_statics(&self, world: &World, climb: &Climbing, posture: &mut Posture) {
        let weight = (kn_person_balance::lipm::Stance::of(&self.layout).mass.value() + self.carried_mass()) * G;
        let point =
            |limb: usize| climb.holds.get(limb).copied().flatten().and_then(|_| self.limb_point(world, climb, limb));
        let feet: Vec<(usize, DVec3)> =
            [(0, 3), (1, 1)].into_iter().filter_map(|(i, l)| Some((i, point(l)?))).collect();
        let hands: Vec<(usize, DVec3)> =
            [(0, 2), (1, 0)].into_iter().filter_map(|(i, l)| Some((i, point(l)?))).collect();
        let count = |n: usize| f64::from(u32::try_from(n).unwrap_or(1).max(1));
        for (i, at) in &feet {
            if let Some(slot) = posture.feet.get_mut(*i) {
                *slot = Some(Support::up(*at, weight / count(feet.len())));
            }
        }
        let mean_y = |v: &[(usize, DVec3)]| v.iter().map(|(_, p)| p.y).sum::<f64>() / count(v.len());
        let toward = climb.ladder.toward;
        let (com, _) = self.centre_of_mass(world);
        let out = (climb.ladder.bottom - com).dot(toward);
        let high = mean_y(&hands) - mean_y(&feet);
        if hands.is_empty() || feet.is_empty() || high <= 0.0 {
            return;
        }
        let pull = (weight * out + climb.conditions.gust.value() * GUST_HEIGHT) / high;
        for (i, at) in &hands {
            if let Some(slot) = posture.hands.get_mut(*i) {
                *slot = Some((*at, toward * (det::max(pull, 0.0) / count(hands.len()))));
            }
        }
    }
}
