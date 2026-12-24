//! Rolling over from lying face up to face down, through the joints' drives alone (§4.4, `docs/decisions.md` §711).
//!
//! The body goes through four poses, each a direction for every limb in the frame of the trunk or the pelvis it hangs on,
//! turned from one to the next at even speed: the far arm and knee come up and are thrown across toward the side rolled
//! to, the trunk twists after them, and the body comes to lie on its front with the arms out from under it. What turns it
//! is the limbs' weight and the push of the far foot on the ground; nothing holds the body itself.

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::G;
use kn_person_body::{Joint, Segment};
use kn_physics::World;
use kn_units::Meters;

use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::flat;

/// One pose of the roll, far and near being the sides away from and toward which the body rolls. A limb is its upper
/// part's tilt from hanging down the body and its way round (0 to the front, positive toward the side rolled to), and its
/// elbow's or knee's bend; the trunk its bend and twist toward that side, and its bend forward. All rad.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Pose {
    far_arm: [f64; 3],
    near_arm: [f64; 3],
    trunk: [f64; 3],
    far_leg: [f64; 3],
    near_leg: [f64; 3],
}

/// The poses, searched in the engine for the quickest roll of a body fallen on its back that leaves it on its front
/// (§711), to two figures.
const POSES: [Pose; 4] = [
    Pose {
        far_arm: [1.01, -1.08, 0.50],
        near_arm: [0.19, -0.29, 1.38],
        trunk: [-0.20, 0.35, 0.34],
        far_leg: [1.29, -0.15, 1.01],
        near_leg: [0.14, -0.79, 0.12],
    },
    Pose {
        far_arm: [2.33, 1.05, 0.37],
        near_arm: [1.13, -0.66, 0.63],
        trunk: [-0.03, 0.53, 0.76],
        far_leg: [0.32, 0.35, 1.32],
        near_leg: [0.94, 0.65, 0.60],
    },
    Pose {
        far_arm: [2.80, 0.37, 0.89],
        near_arm: [0.91, 0.14, 0.75],
        trunk: [0.41, 0.90, 0.79],
        far_leg: [1.68, 0.48, 0.21],
        near_leg: [1.53, -0.31, 0.56],
    },
    Pose {
        far_arm: [1.08, 0.13, 1.30],
        near_arm: [0.15, 1.60, 1.02],
        trunk: [-0.24, 0.62, 0.01],
        far_leg: [0.83, 0.11, 0.29],
        near_leg: [-0.05, -0.30, 0.00],
    },
];
/// When each is reached, s.
const TIMES: [f64; 4] = [0.00, 0.12, 0.47, 0.92];
/// How long the body lies in the last before it pushes itself up, s (estimate, §711).
const RESTS: f64 = 0.1;

/// The gravity left in water under which the crawl does the turning, over the whole (estimate, §962).
const CARRIED: f64 = 0.7;

impl Pose {
    /// `share` of the way from this pose to `other`.
    fn toward(&self, other: &Self, share: f64) -> Self {
        let mix = |a: [f64; 3], b: [f64; 3]| {
            let mut out = a;
            for (x, y) in out.iter_mut().zip(b) {
                *x += (y - *x) * share;
            }
            out
        };
        Self {
            far_arm: mix(self.far_arm, other.far_arm),
            near_arm: mix(self.near_arm, other.near_arm),
            trunk: mix(self.trunk, other.trunk),
            far_leg: mix(self.far_leg, other.far_leg),
            near_leg: mix(self.near_leg, other.near_leg),
        }
    }

    /// The pose `t` s into the roll.
    fn at(t: f64) -> Self {
        let mut now = POSES.first().copied().unwrap_or_default();
        let mut last = 0.0;
        for (pose, at) in POSES.iter().zip(TIMES).skip(1) {
            now = now.toward(pose, det::clamp((t - last) / (at - last), 0.0, 1.0));
            last = at;
        }
        now
    }
}

/// How long after its last pose the body has to come onto its front, still or by pushing itself round, before the roll is begun again, s (estimate).
const AGAIN: f64 = 1.5;

/// How far to a side the ground is looked for before rolling there, m, and how far under the body's middle it has to be found, m
/// (a roll goes about a metre; estimates, §963).
const REACH: [f64; 5] = [0.35, 0.7, 1.05, 1.4, 1.75];
const DROP: f64 = 0.5;

/// A roll under way.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Roll {
    /// The time into it, s.
    t: f64,
    /// Toward the left (+1) or the right (−1).
    side: f64,
}

impl Roll {
    /// Whether the body has gone through the poses.
    pub(crate) fn over(&self) -> bool {
        self.t > TIMES.last().copied().unwrap_or(0.0) + RESTS
    }

    /// Whether it was over so long ago that nothing more comes of it ([`AGAIN`]).
    pub(crate) fn failed(&self) -> bool {
        self.t > TIMES.last().copied().unwrap_or(0.0) + RESTS + AGAIN
    }

    /// Itself with `dt` s more gone by since it was over.
    pub(crate) fn waits(self, dt: f64) -> Self {
        if self.over() { Self { t: self.t + dt, ..self } } else { self }
    }
}

impl Person {
    /// The posture of the roll, begun toward the side the body already leans to and moved on by a step of the world.
    pub(crate) fn rolling(&mut self, world: &World) -> Posture {
        let dt = world.settings().step.value();
        let roll = match self.roll {
            Some(r) => Roll { t: r.t + dt, ..r },
            None => Roll { t: 0.0, side: self.rolls_to(world) },
        };
        self.roll = Some(roll);
        // Afloat, the limbs' weight turns nothing: a stroke or two toward the head does (§962).
        if self.gravity(world) < CARRIED * G {
            return self.crawl(world, roll.t, self.lying_frame(world).0);
        }
        self.roll_pose(world, roll.side, &Pose::at(roll.t))
    }

    /// The side a roll goes to: the one the body leans to already, or, where the ground ends sooner on that side, the other.
    pub(crate) fn rolls_to(&self, world: &World) -> f64 {
        let left = self.lying_frame(world).1;
        let leans = if left.y > 0.0 { -1.0 } else { 1.0 };
        let c = self.centre_of_mass(world).0;
        let hand = self.body(Segment::HandLeft);
        let toward = flat(left).normalize_or(DVec3::ZERO);
        let ground = |by: f64| {
            let from = c + toward * by;
            let to = from - DVec3::Y * DROP;
            hand.is_some_and(|h| world.first_between(h, (from, to), Meters::new(0.0), &self.bodies).is_some())
        };
        let goes_on = |side: f64| REACH.into_iter().take_while(|by| ground(side * by)).count();
        if goes_on(-leans) > goes_on(leans) { -leans } else { leans }
    }

    /// The posture that holds `pose` in a roll toward `side`.
    fn roll_pose(&self, world: &World, side: f64, pose: &Pose) -> Posture {
        let mut posture = Posture::default();
        // How a segment has turned since standing upright.
        let turned = |s: Segment| {
            let now = self.body(s).and_then(|b| world.pose(b)).map_or(DQuat::IDENTITY, |p| p.rotation);
            now * self.spawned.get(s.index()).copied().unwrap_or_default().inverse()
        };
        let front = self.facing();
        let left = DVec3::Y.cross(front);
        let way = |tilt: f64, round: f64| {
            DVec3::NEG_Y * det::cos(tilt) + (front * det::cos(round) + left * (side * det::sin(round))) * det::sin(tilt)
        };
        let (torso, pelvis) = (turned(Segment::Torso), turned(Segment::Pelvis));
        for (arm, leg, left) in [(pose.far_arm, pose.far_leg, side < 0.0), (pose.near_arm, pose.near_leg, side >= 0.0)]
        {
            let (shoulder, elbow) =
                if left { (Joint::ShoulderLeft, Joint::ElbowLeft) } else { (Joint::ShoulderRight, Joint::ElbowRight) };
            let [tilt, round, bend] = arm;
            posture.set(shoulder, self.child_toward(world, shoulder, torso * way(tilt, round)).unwrap_or_default());
            posture.set(elbow, self.flexed(elbow, bend).unwrap_or_default());
            let joints = Leg::of(usize::from(!left));
            let [tilt, round, bend] = leg;
            posture
                .set(joints.hip, self.child_toward(world, joints.hip, pelvis * way(tilt, round)).unwrap_or_default());
            posture.set(joints.knee, self.knee_offset(joints, bend).unwrap_or_default());
        }
        let [bend, twist, forward] = pose.trunk;
        let trunk = DQuat::from_axis_angle(DVec3::Y, side * twist)
            * DQuat::from_axis_angle(left, forward)
            * DQuat::from_axis_angle(front, -side * bend);
        posture.set(Joint::Lumbar, self.upright.inverse() * trunk * self.upright);
        posture
    }
}
