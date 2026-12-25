//! Getting up from lying face down, through the joints' drives alone (§4.4, `docs/decisions.md` §401).
//!
//! The push-up stage in two parts. First the hands are placed beside the chest, a little outside and behind the
//! shoulders, the elbows bent out and up: each arm's shoulder and elbow are set by a two-link solve for the wrist,
//! the arm's twist set so the elbow bends in the plane of the solve. Only then do the arms push: the upper arms
//! down and a little ahead ([`PUSHES_BACK`]) and the elbows straight, the thighs down and the shanks back. Aimed at once, the arms lying along
//! the sides could not lift a chest pressed onto them: the shoulders stood 60–70° off their aim at 95 N·m and the
//! hands never moved. Pushed from beside the chest, the body comes up onto its hands and feet, the hips high, the
//! centre of mass past §4.4's 0.40 of its standing height.
//!
//! A body that its arms caught off the ground is let down on them first, the elbows giving (§955): the hands stand close together
//! under the shoulders then, and neither a push from there nor a chest dropped as both hands left the ground came up straight.
//!
//! The palms are laid flat, the fingers ahead: a hand still lying on its edge or folded back is lifted over its place and
//! set down again, and the arms wait for both hands and a body lying still (§711). Pushed off a folded hand the body
//! came up skewed and the rise fell.
//!
//! The rise from there is [`crate::lunge`]'s; a body lying face up first rolls over ([`crate::roll`]).

use kn_math::{DMat3, DQuat, DVec3, det};
use kn_person_body::Joint;
use kn_physics::World;

use crate::hold::Posture;
use crate::lunge::Kind;
use crate::rig::Person;
use crate::step::flat;

/// How long the hands are given to come beside the chest before the arms push, s (estimate: §4.4 gives the whole
/// push-up 0.5–0.7 s).
pub const PLACING: f64 = 0.4;
/// How long into the push-up a push that has brought the body no higher for §4.4's 3 s is begun again, s (estimate).
pub const PUSHED: f64 = PLACING + 1.5;
/// The last part of [`PLACING`], s, which runs only once both hands are down and the body lies still, but for this share of
/// its speed: a hand that cannot get down holds the push up for about a second (estimates, §711).
const SETTLES: f64 = 0.06;
const WAITS: f64 = 0.06;
/// How near its place a hand counts as down, m, after a fall onto the front and after a roll, whose hands come from farther
/// and stop short on an edge or folded; and the centre of mass's speed under which the body lies still, m/s
/// (estimates, §711).
const PLACED: f64 = 0.09;
const PLACED_ROLLED: f64 = 0.04;
const STILL: f64 = 0.08;
/// Where each hand is placed: out from the shoulder, back from it toward the feet, and the wrist's height over the
/// ground, m (estimates: a push-up's hands, the palm's thickness).
const OUT: f64 = 0.12;
const BACK: f64 = 0.05;
const WRIST: f64 = 0.03;
/// How high over its place a hand that is not yet over it, palm down, is carried there, m, how near counts as over it, m,
/// and how level the palm is then, the cosine of its tilt (estimates, §711).
const CARRIED: f64 = 0.1;
const OVER: f64 = 0.06;
const LEVEL: f64 = 0.8;
/// How high over its wrist a shoulder is with the chest still off the ground, m, and how far over where it is each hand is
/// aimed to let the chest down, the elbows giving out to the sides, m (estimates, §955).
const HELD_UP: f64 = 0.2;
const LETS_DOWN: f64 = 0.12;
/// How far ahead of straight down the arms push, over how far down: the push carries the body back over its feet as well as up. Pushed
/// straight down, 35 of 80 people 1.55 m tall were not up again in 12 s, and 4 with this (tried, §1594: 0.12 to 0.36). On ice, where the
/// hands would slide, straight down is best.
const PUSHES_BACK: f64 = 0.25;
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
        if t <= 0.0 && self.on_their_arms(world) {
            for (shoulder, elbow, wrist, side) in ARMS {
                let Some(hand) = self.anchor(world, wrist) else { continue };
                set(wrist, self.palm_flat(world, wrist, ahead, side));
                let up = DVec3::Y * LETS_DOWN;
                if let Some((q_s, q_e)) = self.arm_to(
                    world,
                    (shoulder, elbow, wrist),
                    hand + up,
                    flat(left * side).normalize_or(DVec3::ZERO) + DVec3::Y,
                ) {
                    set(shoulder, Some(q_s));
                    set(elbow, Some(q_e));
                }
            }
            return posture;
        }
        if t < PLACING {
            for (shoulder, elbow, wrist, side) in ARMS {
                let out = flat(left * side).normalize_or(DVec3::ZERO);
                let Some(place) = self.palm_place(world, shoulder, ahead, out) else { continue };
                let there = self.anchor(world, wrist).is_some_and(|w| flat(w - place).length() < OVER);
                let at = if there && self.palm_down(world, wrist) > LEVEL { place } else { place + DVec3::Y * CARRIED };
                set(wrist, self.palm_flat(world, wrist, ahead, side));
                if let Some((q_s, q_e)) = self.arm_to(world, (shoulder, elbow, wrist), at, out + DVec3::Y) {
                    set(shoulder, Some(q_s));
                    set(elbow, Some(q_e));
                }
            }
            return posture;
        }
        let (normal, along) = self.lies_along(ahead);
        // A push square to a slope carries the body down it: the limbs are set to lean against that.
        let down = (down + flat(normal) * self.tuned(self.rises_as(world)).leans).normalize_or(down);
        let back = if self.rises_as(world) == Kind::UpSlick { 0.0 } else { PUSHES_BACK };
        let arms = (down + along * back).normalize_or(down);
        for (joint, toward) in
            [(Joint::ShoulderLeft, arms), (Joint::ShoulderRight, arms), (Joint::HipLeft, down), (Joint::HipRight, down)]
        {
            set(joint, self.child_toward(world, joint, toward));
        }
        for joint in [Joint::KneeLeft, Joint::KneeRight] {
            set(joint, self.child_toward(world, joint, -along));
        }
        for (_, _, wrist, side) in ARMS {
            set(wrist, self.palm_flat(world, wrist, ahead, side));
        }
        posture
    }

    /// Whether the arms the body was caught on still hold its chest up off the ground.
    fn on_their_arms(&self, world: &World) -> bool {
        ARMS.into_iter().all(|(shoulder, _, wrist, _)| {
            self.anchor(world, shoulder).zip(self.anchor(world, wrist)).is_some_and(|(s, w)| s.y - w.y > HELD_UP)
        })
    }

    /// The offset of `wrist` that lays its hand flat on the ground, the palm down and the fingers `ahead`, on the left
    /// (`side` +1) or the right (−1).
    pub(crate) fn palm_flat(&self, world: &World, wrist: Joint, ahead: DVec3, side: f64) -> Option<DQuat> {
        let forearm = world.pose(self.body(wrist.parent())?)?.rotation;
        // The hand hangs with its long axis (local x) down, its thumb (y) forward and its palm (∓z) toward the body.
        let (normal, ahead) = self.lies_along(ahead);
        let palm = -normal * side;
        let want = DQuat::from_mat3(&DMat3::from_cols(ahead, palm.cross(ahead), palm));
        Some(forearm.inverse() * want * self.rest.get(wrist.index())?.inverse())
    }

    /// How level the hand of `wrist` lies: 1 flat, palm down or up, 0 on its edge.
    fn palm_down(&self, world: &World, wrist: Joint) -> f64 {
        self.body(wrist.child()).and_then(|b| world.pose(b)).map_or(0.0, |p| (p.rotation * DVec3::Z).y.abs())
    }

    /// Where the hand of `shoulder` is placed for the push, its wrist's, the body's side toward `out`.
    fn palm_place(&self, world: &World, shoulder: Joint, ahead: DVec3, out: DVec3) -> Option<DVec3> {
        let at = flat(self.anchor(world, shoulder)?) + out * OUT - ahead * BACK;
        Some(at + DVec3::Y * (self.lies_at(at) + WRIST))
    }

    /// The time into the push-up a step of the world after `t`, run slow while the push waits for the hands ([`SETTLES`]).
    pub(crate) fn push_up_time(&self, world: &World, t: f64, ahead: DVec3, left: DVec3) -> f64 {
        let dt = world.settings().step.value();
        if t <= 0.0 && self.on_their_arms(world) {
            return 0.0;
        }
        if !(PLACING - SETTLES..PLACING).contains(&t) {
            return t + dt;
        }
        let near = if self.roll.is_some() { PLACED_ROLLED } else { PLACED };
        let down = |(shoulder, _, wrist, side): (Joint, Joint, Joint, f64)| {
            let out = flat(left * side).normalize_or(DVec3::ZERO);
            let at = self.palm_place(world, shoulder, ahead, out).zip(self.anchor(world, wrist));
            at.is_none_or(|(place, wrist)| (place - wrist).length() < near)
        };
        let still = (self.centre_of_mass(world).1 - self.borne_along(world)).length() < STILL;
        t + if still && ARMS.into_iter().all(down) { dt } else { WAITS * dt }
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
        let faces = self.turned();
        let d0 = faces * (a_e - a_s).normalize_or(DVec3::NEG_Y);
        let a0 = faces * self.layout.joint(elbow)?.axis;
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
