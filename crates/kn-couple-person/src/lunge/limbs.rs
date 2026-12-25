//! The limbs under a lunge's push: the bearing legs and arms, and the foot in the air.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::{G, Stance};
use kn_person_body::{Joint, Segment};
use kn_physics::World;

use super::carry::NEAREST;
use super::push::{From, Shared};
use super::{Lunge, Phase};
use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::statics::Support;
use crate::step::minimum_jerk;

/// The ankle torques' low-pass corner, Hz (estimate, `docs/decisions.md` §539).
const SMOOTHING: f64 = 12.0;
/// How far under its place a foot in the air is aimed as it comes down, so it meets the ground, m, and how long the press
/// takes to come in, s (a walking swing's, §416).
const PRESS: f64 = 0.02;
const PRESSING: f64 = 0.1;
/// The same press for the foot stepping up under the body, m (estimate, §539).
const REACHED: f64 = 0.03;
/// The load under which a foot down in a standing step is held by its ankle, N (tried, §958): fed the torque meant for a loaded one, it spun on
/// its toe.
const LIGHT: f64 = 40.0;
/// How far under where it is such a foot's leg holds it, m, so that one that only brushes the ground with its toe comes down (tried,
/// §1505).
const LET_DOWN: f64 = 0.005;
/// How far over a step's nose the foot is held until its heel is past it, m (§468).
const NOSE_CLEAR: f64 = 0.04;
/// The heel's highest asked over the toes, rad: past it only as far as the foot already stands (estimate, §539), and
/// the highest while the toes are pressed back for the ground.
const HEEL_HIGHEST: f64 = 0.9;
const TOES_HIGHEST: f64 = 1.2;
/// The share of its length at which an arm lets go of the ground (estimate, §539).
const ARM_OUT: f64 = 0.97;
/// The lean over which an arm that has let go hangs down rather than along the trunk, rad (estimate, §539).
const HANGS: f64 = 0.2;
/// The arms' joints and hands, left then right.
const ARMS: [(Joint, Joint, Joint, Segment, f64); 2] = [
    (Joint::ShoulderLeft, Joint::ElbowLeft, Joint::WristLeft, Segment::HandLeft, 1.0),
    (Joint::ShoulderRight, Joint::ElbowRight, Joint::WristRight, Segment::HandRight, -1.0),
];

impl Person {
    /// The joints under `shared`: the legs that bear, soft on their springs with their forces fed forward, the foot in the
    /// air on its way, the hands on the ground; `short` how far the rear leg falls short standing on its toes, if it
    /// does.
    pub(super) fn lunge_posture(
        &mut self,
        world: &World,
        lunge: &mut Lunge,
        shared: &Shared,
        (heading, pelvis, short): (DVec3, DQuat, Option<f64>),
    ) -> Posture {
        let mut posture = Posture::default();
        let k = self.tuned(lunge.kind);
        let axis = DVec3::Y.cross(heading).normalize_or(DVec3::Z);
        let (c, _) = self.centre_of_mass(world);
        for side in [0, 1] {
            let leg = Leg::of(side);
            let Some(ankle) = self.ankle(world, leg.ankle) else { continue };
            if let Some((to, foot)) = self.aloft(world, lunge, side, (ankle, axis)) {
                self.leg_to(world, leg, (to, foot), &mut posture);
                if let Some(free) = posture.free.get_mut(side) {
                    *free = true;
                }
                if let Some(last) = self.ankle_torques.get_mut(side) {
                    *last = None;
                }
                continue;
            }
            let (force, at, moment) = shared.on(From::Sole(side), ankle);
            let at = at.unwrap_or(ankle - DVec3::Y * self.sole_plan().ankle.value());
            let toes = short.filter(|_| side != lunge.front);
            // In a standing step the foot that has come down stays where it did.
            let standing = lunge.kind.is_standing_step();
            let light = standing && toes.is_none() && self.pushed_up(world, leg.foot) < LIGHT;
            let down = if light { LET_DOWN } else { 0.0 };
            let held = if standing && side == lunge.front { lunge.foot.with_y(ankle.y - down) } else { ankle };
            if let Some(slot) = posture.feet.get_mut(side) {
                let twist = (moment - (at - ankle).cross(force)).y;
                *slot = Some(Support { at, force, twist });
            }
            if let Some(slot) = posture.yielding.get_mut(side) {
                let [stiffness, damping] = k.legs;
                // Water that leaves them less to bear wants them as much softer to step on the spot (§962).
                let bears = if standing { self.gravity(world) / G } else { 1.0 };
                *slot = Some((stiffness * bears, damping));
            }
            if let Some(torque) = self.ankle_torques.get_mut(side) {
                let last = torque.get_or_insert(moment);
                let share = 1.0 - det::exp(-core::f64::consts::TAU * SMOOTHING * world.settings().step.value());
                *last += (moment - *last) * share;
                // On its toes the foot takes the ankle's torque itself; hardly loaded, its ankle holds it still.
                if light {
                    if let Some(o) = self.foot_offset(world, leg, self.landing_level(lunge, leg)) {
                        posture.set(leg.ankle, o);
                    }
                } else if let (None, Some(slot)) = (toes, posture.ankle_torques.get_mut(side)) {
                    *slot = Some(*last);
                }
            }
            let Some(hip) = self.anchor(world, leg.hip) else { continue };
            let hip = hip + (lunge.at - c).clamp_length_max(NEAREST);
            let bend = self.bend_between(leg, hip, held).and_then(|b| self.bend_offsets_from(leg, b, pelvis));
            if let Some((h, n)) = bend {
                posture.set(leg.hip, h);
                posture.set(leg.knee, n);
            }
            if let Some(short) = toes {
                // The heel up as far as the leg falls short.
                let up = det::max(self.heel_up(world, side), 0.0);
                let more = det::clamp(det::max(short, 0.0) / Stance::of(&self.layout).foot.ahead.value(), 0.0, 0.8);
                let pitch = det::clamp(up + more, 0.0, det::max(up, HEEL_HIGHEST));
                if let Some(o) = self.foot_offset(world, leg, DQuat::from_axis_angle(axis, pitch) * self.level(leg)) {
                    posture.set(leg.ankle, o);
                }
            }
        }
        if lunge.uses_hands() {
            self.lunge_arms(world, lunge, shared, heading, &mut posture);
        }
        if let Some(p) = self.body(Segment::Pelvis).and_then(|b| world.pose(b)) {
            let lumbar = DQuat::from_axis_angle(p.rotation.inverse() * axis, k.trunk * lunge.lean);
            posture.set(Joint::Lumbar, lumbar);
        }
        posture
    }

    /// Where foot `side` goes and how it is turned, off the ground: none while it bears.
    fn aloft(
        &self,
        world: &World,
        lunge: &Lunge,
        side: usize,
        (ankle, axis): (DVec3, DVec3),
    ) -> Option<(DVec3, DQuat)> {
        let k = self.tuned(lunge.kind);
        let leg = Leg::of(side);
        let level = self.landing_level(lunge, leg);
        // A foot that has only just come off the ground bears again by itself, but one that comes up from hands and feet lifts early (§1501).
        let on =
            if lunge.uses_hands() { self.ground_under(world, leg.foot) } else { self.stands_upon(world, leg.foot) };
        let lifted = on.is_none();
        let on_path = |path: kn_person_motion::gait::SwingPath, t: f64, time: f64, press: f64| {
            if t < time {
                path.at(t / time)
            } else {
                path.to - DVec3::Y * (press * minimum_jerk((t - time) / PRESSING))
            }
        };
        match (lunge.phase, lunge.path) {
            (Phase::Reach(t), Some(path)) if side == lunge.front => Some((on_path(path, t, k.swing, REACHED), level)),
            _ if side == lunge.front => lifted.then(|| (lunge.foot - DVec3::Y * PRESS, level)),
            // The rear toes pressed back for the ground they have left.
            (Phase::Both, _) if lifted => {
                let up = det::clamp(self.heel_up(world, side), 0.0, TOES_HIGHEST);
                Some((ankle - DVec3::Y * k.toes, DQuat::from_axis_angle(axis, up) * level))
            }
            // Beside the front foot, but off the ground again: back down onto it.
            (Phase::Beside, Some(path)) if lifted => Some((path.to - DVec3::Y * PRESS, level)),
            (Phase::Alone(t), Some(path)) => {
                let at = on_path(path, t, k.swing, PRESS);
                // Its way over, it comes down where it is, if only its ball is on the step.
                let late = t > k.swing && self.ball_past_nose(&path, ankle);
                let least = path.over_nose(ankle, &self.sole_plan(), NOSE_CLEAR).filter(|_| !late);
                Some((at.with_y(least.map_or(at.y, |y| det::max(at.y, y))), level))
            }
            _ => None,
        }
    }

    /// `leg` placed with its ankle at `to` and its foot turned to `foot`, world, from its hip where it stands.
    fn leg_to(&self, world: &World, leg: Leg, (to, foot): (DVec3, DQuat), posture: &mut Posture) {
        if let Some((h, n)) = self.bend_to(world, leg, to).and_then(|b| self.bend_offsets(world, leg, b)) {
            posture.set(leg.hip, h);
            posture.set(leg.knee, n);
        }
        if let Some(o) = self.foot_offset(world, leg, foot) {
            posture.set(leg.ankle, o);
        }
    }

    /// `leg`'s foot's rotation standing level, world.
    fn level(&self, leg: Leg) -> DQuat {
        self.spawned.get(leg.foot.index()).copied().unwrap_or_default()
    }

    /// `leg`'s foot's rotation as it comes down off the ground: level, and in a standing step along the step's heading.
    fn landing_level(&self, lunge: &Lunge, leg: Leg) -> DQuat {
        let level = self.level(leg);
        match self.course.filter(|_| lunge.kind.is_standing_step()) {
            Some(course) => DQuat::from_rotation_arc(self.facing(), course) * level,
            None => self.sole_tilt(lunge.kind) * level,
        }
    }

    /// The arms of a rise from the ground: a hand that bears keeps its wrist where it is planted, its load fed forward,
    /// until its arm runs out or the body stands high enough; one that has let go hangs down.
    fn lunge_arms(&self, world: &World, lunge: &mut Lunge, shared: &Shared, heading: DVec3, posture: &mut Posture) {
        let k = self.tuned(lunge.kind);
        let across = DVec3::Y.cross(heading);
        let stands = (lunge.kind, lunge.foot);
        let level = lunge.foot.y - self.sole_plan().ankle.value();
        let high = self.centre_of_mass(world).0.y - level > k.hands_off;
        let reaching = matches!(lunge.phase, Phase::Reach(_));
        for (i, ((shoulder, elbow, wrist, hand, out), planted)) in ARMS.iter().zip(&mut lunge.wrists).enumerate() {
            let Some(at) = *planted else {
                if lunge.lean > HANGS
                    && let Some(q) = self.child_toward(world, *shoulder, DVec3::NEG_Y)
                {
                    posture.set(*shoulder, q);
                }
                continue;
            };
            let (force, ..) = shared.on(From::Hand(i), at);
            if let (Some(slot), Some(p)) = (posture.hands.get_mut(i), self.body(*hand).and_then(|b| world.pose(b))) {
                *slot = Some((p.position.with_y(self.lunge_ground(stands, p.position)), force));
            }
            if let Some(bears) = posture.bearing.get_mut(i) {
                *bears = true;
            }
            if let Some((s, e)) = self.arm_to(world, (*shoulder, *elbow, *wrist), at, across * *out + DVec3::Y) {
                posture.set(*shoulder, s);
                posture.set(*elbow, e);
            }
            if let Some(o) = self.as_it_lies(world, *wrist) {
                posture.set(*wrist, o);
            }
            let reach = self.anchor(world, *shoulder).map_or(0.0, |s| (s - at).length());
            let arm = |j: Joint| self.layout.joint(j).map(|p| p.anchor);
            let length = arm(*shoulder).zip(arm(*wrist)).map_or(0.0, |(s, w)| (s - w).length());
            if !reaching && (high || reach > ARM_OUT * length) {
                *planted = None;
            }
        }
    }

    /// The offset that keeps `joint`'s child as it lies now.
    fn as_it_lies(&self, world: &World, joint: Joint) -> Option<DQuat> {
        let parent = world.pose(self.body(joint.parent())?)?.rotation;
        let child = world.pose(self.body(joint.child())?)?.rotation;
        Some(parent.inverse() * child * self.rest.get(joint.index())?.inverse())
    }
}
