//! The climb out of a trench without a ladder: the mantle (`person-motion-interaction.md` §5.1, PER-21 (a);
//! `docs/decisions.md` §957).
//!
//! Standing before a wall about chest high, the person lays both hands on its edge, hauls the chest over them, swings both
//! legs up beside them into a frog's crouch, and shuffles on from there, hands first, until the feet are over the ground above.
//! There they settle and get up as after any fall ([`crate::getup`]). A row of poses, each reached along a straight line in
//! its time; everything goes through the joints' drives inside their strength, and the hands hold by nothing but their
//! weight and friction on the edge. The poses know nothing of how the climb goes but this: a body that drifts to a side, as the
//! hips bump the edge, is steered back by the hands.
//!
//! It is refused where the arms could not do it: over a wall higher than [`HIGHEST`] a person needs a ladder (OSHA 29 CFR
//! 1926.651(c)(2) asks for one from 1.2 m), and under [`LOWEST`] the hands would find the edge at the hips. An edge that
//! crumbles under the hands ends the climb where it is, and the person falls back as from anything else.

mod haul;

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::fall::State;
use kn_person_body::{Joint, Segment};
use kn_physics::{BodyId, World};
use kn_units::{Meters, Newtons, Pascals, Radians};

use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::{Gait, flat};
use crate::walk::turn::between;

use haul::HAUL;
pub use haul::HIGHEST_OUT;
pub(crate) use haul::Haul;

/// The lowest wall climbed (tried, §957): under it the hands find the edge at the hips.
pub const LOWEST: Meters = Meters::new(0.88);
/// The highest (tried, §957): over it the haul fails.
pub const HIGHEST: Meters = Meters::new(1.04);
/// How far before the wall the ankles stand, m, how much nearer or farther still serves, and how far round from facing it
/// (tried, §957).
const BEFORE: f64 = 0.30;
const NEARER: f64 = 0.045;
const ASKEW: f64 = 0.15;
/// How still the body is when it begins, m/s.
const STILL: f64 = 0.1;
/// Where each wrist goes: past the edge, over it, and out from the middle, m (the palm's length and thickness, a little wider
/// than the shoulders).
const PAST: f64 = 0.05;
const OVER: f64 = 0.03;
const OUT: f64 = 0.24;
/// How long the person stands before the arms reach, and when each part of the reach ends, s: back and up over the edge, down
/// toward it, and onto it.
const STANDS: f64 = 0.25;
const LIFTS: f64 = 0.5;
const LOWERS: f64 = 0.75;
const REACHES: f64 = 1.0;
/// Between when the hands carry the climb, s: from the end of the swing that lays them on the edge to the end of the crouch.
const HANGS: [f64; 2] = [2.36, 4.0];
/// How long both hands may be off the edge meanwhile, s: a palm that shifts its hold (estimate).
const LETS_GO: f64 = 0.15;
/// How far to the side the hands reach for each metre the body has drifted there, and at most, m (tried, §957).
const STEERS: f64 = 1.0;
const STEERED: f64 = 0.3;
/// How far back from the edge a hand's push reaches, and how broad it is, m: the hand's length past the edge and its breadth.
const HAND: [f64; 2] = [0.15, 0.09];

/// One pose, the same left and right, angles in rad.
#[derive(Clone, Copy, Debug, Default)]
struct Pose {
    /// How long the body takes to it from the one before, s.
    takes: f64,
    /// Where the wrists are, from their places on the edge ahead and up, m.
    hands: [f64; 2],
    /// The trunk's lean forward over the pelvis.
    trunk: f64,
    /// The thighs tilted from the pelvis's down toward its front, that way turned round to each leg's own side, and the knees'
    /// bend.
    legs: [f64; 3],
    /// The toes' point down.
    toes: f64,
}

const fn pose(takes: f64, hands: [f64; 2], trunk: f64, legs: [f64; 3], toes: f64) -> Pose {
    Pose { takes, hands, trunk, legs, toes }
}

/// The poses, searched (§957): the hands swung onto the edge, the haul, the legs drawn up into a frog's crouch and a rest in it;
/// then the hands reach on, the legs drawn up behind them once more and kicked back.
const POSES: [Pose; 12] = [
    pose(0.664, [0.108, 0.278], 0.259, [-0.253, 0.081, 0.122], -0.943),
    pose(0.694, [-0.099, -0.006], 0.567, [1.650, 0.858, 0.920], -0.204),
    pose(0.347, [0.118, -0.320], 0.402, [1.036, 0.594, 0.811], -0.074),
    pose(0.301, [0.303, -0.284], 0.270, [0.478, 0.698, 2.251], -0.756),
    pose(0.124, [0.085, -0.152], 0.331, [0.793, 0.189, 1.518], -0.349),
    pose(0.406, [0.108, -0.007], 1.319, [0.545, 0.979, 0.058], 0.132),
    pose(0.450, [0.120, -0.400], 0.963, [1.980, 1.200, 0.492], 0.812),
    pose(0.400, [0.120, -0.400], 0.963, [1.980, 1.200, 0.492], 0.812),
    pose(0.365, [0.048, 0.448], 1.095, [2.390, 0.149, 2.315], -0.955),
    pose(0.503, [1.174, 0.0], 0.283, [1.639, 0.830, 1.924], -0.466),
    pose(0.623, [0.398, -0.185], 0.657, [-0.036, 1.304, 2.245], 0.518),
    pose(0.436, [1.087, -0.056], 1.057, [-0.500, 0.758, 0.720], -0.327),
];

/// How many of them come before the rest in the frog's crouch, from where a climb out of the water goes on alike.
const CROUCH: usize = 7;

impl Pose {
    /// `share` of the way from this pose to `other`.
    fn toward(&self, other: &Self, share: f64) -> Self {
        fn mix<const N: usize>(a: [f64; N], b: [f64; N], share: f64) -> [f64; N] {
            let mut out = a;
            for (x, y) in out.iter_mut().zip(b) {
                *x += (y - *x) * share;
            }
            out
        }
        Self {
            takes: other.takes,
            hands: mix(self.hands, other.hands, share),
            trunk: self.trunk + (other.trunk - self.trunk) * share,
            legs: mix(self.legs, other.legs, share),
            toes: self.toes + (other.toes - self.toes) * share,
        }
    }

    /// The pose `t` s after the hands are on the edge, for a climb `out` of the water or up from the ground; none once the last
    /// is over.
    fn at(t: f64, out: bool) -> Option<Self> {
        let (mut last, mut from) = (0.0, Self::default());
        let (first, then) = if out { (&HAUL[..], CROUCH) } else { (&POSES[..], POSES.len()) };
        for pose in first.iter().chain(POSES.iter().skip(then)) {
            if t < last + pose.takes {
                return Some(from.toward(pose, det::max(t - last, 0.0) / pose.takes));
            }
            last += pose.takes;
            from = *pose;
        }
        None
    }
}

/// The edge of a wall to climb over.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Edge {
    /// A point on the edge, world.
    pub at: DVec3,
    /// The way over it, horizontal, square to the edge.
    pub over: DVec3,
    /// The most it bears under each hand before it breaks off ([`edge_bears`]); none where nothing a person does breaks it.
    pub bears: Option<Newtons>,
}

/// Why a climb is not begun.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Refusal {
    /// The person does not stand still on both feet.
    NotStanding,
    /// The wall is higher than [`HIGHEST`] by this: it takes a ladder, or a step cut in it.
    TooHigh(Meters),
    /// It is lower than [`LOWEST`] by this.
    TooLow(Meters),
    /// They are not swimming ([`Person::haul_out`]).
    NotSwimming,
    /// They do not stand before it, facing it ([`Person::climbing_place`]).
    NotBefore,
}

/// Where the wrists go, left then right: in the frame of what they lie on, which may move, or world with nothing found there.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Rests {
    on: Option<BodyId>,
    at: [DVec3; 2],
}

impl Rests {
    /// At `at`, world, on the body `on`.
    fn on(world: &World, on: Option<BodyId>, at: [DVec3; 2]) -> Self {
        match on.and_then(|b| Some((b, world.pose(b)?.inverse()))) {
            Some((b, pose)) => Self { on: Some(b), at: at.map(|p| pose.transform_point(p)) },
            None => Self { on: None, at },
        }
    }

    /// Where they are now, world; none once what they lay on is gone.
    fn now(&self, world: &World) -> Option<[DVec3; 2]> {
        let Some(on) = self.on else { return Some(self.at) };
        let pose = world.pose(on)?;
        Some(self.at.map(|p| pose.transform_point(p)))
    }
}

/// A climb under way.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Mantle {
    /// Since it began, s.
    t: f64,
    /// Where the wrists go on the edge.
    wrists: Rests,
    /// The most the edge bears under each hand, N.
    bears: Option<f64>,
    /// How long neither hand has borne on anything, s.
    loose: f64,
    /// Whether it is out of the water ([`haul`]).
    #[serde(default)]
    out: bool,
}

/// The most the edge of a cut face bears under one hand, N: the wedge of soil under the hand slides out along the plane at
/// `45° + φ/2`, held by its cohesion alone, `2 c b l tan(45° + φ/2)` with `b` how far back the hand reaches and `l` its breadth
/// (Coulomb's wedge, the wedge's own few newtons left out).
#[must_use]
pub fn edge_bears(cohesion: Pascals, friction: Radians) -> Newtons {
    let [back, breadth] = HAND;
    let plane = core::f64::consts::FRAC_PI_4 + 0.5 * friction.value();
    Newtons::new(2.0 * cohesion.value() * back * breadth * det::sin(plane) / det::cos(plane))
}

impl Person {
    /// Where the ankles' middle stands to climb over `edge`, before the point of it they are nearest, facing it
    /// ([`Self::placing_posture`] brings them there).
    #[must_use]
    pub fn climbing_place(&self, world: &World, edge: &Edge) -> DVec3 {
        let mid = self.ankles(world).unwrap_or(edge.at);
        let over = flat(edge.over).normalize_or(DVec3::X);
        flat(mid + over * ((edge.at - mid).dot(over) - BEFORE)) + DVec3::Y * mid.y
    }

    /// Begins the climb over `edge`; [`Self::balance_posture`] then goes through it.
    ///
    /// # Errors
    /// Why it cannot be done from here.
    pub fn climb_over(&mut self, world: &World, edge: &Edge) -> Result<(), Refusal> {
        if !self.stands_ready(world) {
            return Err(Refusal::NotStanding);
        }
        let ground = det::min(self.ground_height(world, 0), self.ground_height(world, 1));
        let height = Meters::new(edge.at.y - ground);
        if height > HIGHEST {
            return Err(Refusal::TooHigh(height - HIGHEST));
        }
        if height < LOWEST {
            return Err(Refusal::TooLow(LOWEST - height));
        }
        let over = flat(edge.over).normalize_or(DVec3::X);
        let mid = self.ankles(world).ok_or(Refusal::NotStanding)?;
        let before = (edge.at - mid).dot(over);
        if (before - BEFORE).abs() > NEARER || between(self.facing(), over).abs() > ASKEW {
            return Err(Refusal::NotBefore);
        }
        let middle = flat(mid + over * before) + DVec3::Y * edge.at.y;
        let left = DVec3::Y.cross(over);
        let wrists = [OUT, -OUT].map(|out| middle + over * PAST + left * out + DVec3::Y * OVER);
        // What the palms will lie on: it may be a vehicle's bed, or a boat's deck.
        let above = middle + over * PAST;
        let hand = self.body(Segment::HandLeft).ok_or(Refusal::NotBefore)?;
        let under = above - DVec3::Y * HAND[0];
        let seen = world.first_between(hand, (above + DVec3::Y * HAND[0], under), Meters::new(0.0), &self.bodies);
        let wrists = Rests::on(world, seen.map(|(on, _)| on), wrists);
        self.mantle = Some(Mantle { t: 0.0, wrists, bears: edge.bears.map(Newtons::value), loose: 0.0, out: false });
        Ok(())
    }

    /// Whether the person stands still on both feet with nothing else under way.
    fn stands_ready(&self, world: &World) -> bool {
        let (_, v) = self.centre_of_mass(world);
        self.fall_state() == State::Standing
            && self.gait == Gait::Standing
            && self.walk.is_none()
            && self.mantle.is_none()
            && (v - self.support.velocity).length() < STILL
            && [0, 1].into_iter().all(|s| self.ground_under(world, Leg::of(s).foot).is_some())
    }

    /// Whether the person is climbing over an edge.
    #[must_use]
    pub const fn is_climbing_over(&self) -> bool {
        self.mantle.is_some()
    }

    /// The climb's posture, moved on by a step of the world; none when no climb is under way, or as it ends: gone through, or the
    /// edge given way, and the body goes down where it is.
    pub(crate) fn climbing_over(&mut self, world: &World, heading: DVec3) -> Option<Posture> {
        let climb = self.mantle?;
        let dt = world.settings().step.value();
        let pushes = [Segment::HandLeft, Segment::HandRight].map(|h| self.pushed_up(world, h));
        let [from, to] = HANGS;
        let holding = climb.out || climb.t < from || climb.t > to || pushes.iter().any(|p| *p > 0.0);
        let loose = if holding { 0.0 } else { climb.loose + dt };
        let broken = climb.bears.is_some_and(|most| pushes.iter().any(|p| *p > most));
        let pose = if climb.t < REACHES { Some(Pose::default()) } else { Pose::at(climb.t - REACHES, climb.out) };
        let goes_on = pose.zip(climb.wrists.now(world)).filter(|_| loose < LETS_GO && !broken && !self.is_out());
        let Some((pose, wrists)) = goes_on else {
            self.mantle = None;
            self.gait = Gait::Standing;
            (self.getup, self.roll) = (None, None);
            self.fall.goes_down();
            return None;
        };
        self.mantle = Some(Mantle { t: climb.t + dt, loose, ..climb });
        if climb.t >= REACHES {
            return Some(self.over_pose(world, &pose, wrists));
        }
        let mut posture = self.standing_posture(world, heading);
        if climb.t >= STANDS {
            let front = self.facing();
            let by = if climb.t < LIFTS {
                DVec3::Y * 0.2 - front * 0.12
            } else if climb.t < LOWERS {
                DVec3::Y * 0.15
            } else {
                DVec3::ZERO
            };
            self.arms_to(world, wrists.map(|w| w + by), &mut posture);
        }
        Some(posture)
    }

    /// How hard `segment` is pushed up by what it lies on, N.
    pub(crate) fn pushed_up(&self, world: &World, segment: Segment) -> f64 {
        let mut touches = Vec::new();
        if let Some(b) = self.body(segment).filter(|_| self.may_touch(world, segment.index())) {
            world.touches(b, &mut touches);
        }
        touches.iter().filter(|t| !self.bodies.contains(&t.other)).map(|t| det::max(t.force.y, 0.0)).sum()
    }

    /// Sets both arms in `posture` so that the wrists come to `to`, left then right (world), the palms down and the elbows out.
    fn arms_to(&self, world: &World, to: [DVec3; 2], posture: &mut Posture) {
        let front = self.facing();
        let left = DVec3::Y.cross(front);
        let arms = [
            (Joint::ShoulderLeft, Joint::ElbowLeft, Joint::WristLeft, 1.0),
            (Joint::ShoulderRight, Joint::ElbowRight, Joint::WristRight, -1.0),
        ];
        for ((shoulder, elbow, wrist, side), at) in arms.into_iter().zip(to) {
            let hint = left * side - front * 0.5 + DVec3::Y * 0.3;
            if let Some((s, e)) = self.arm_to(world, (shoulder, elbow, wrist), at, hint) {
                posture.set(shoulder, s);
                posture.set(elbow, e);
            }
            if let Some(o) = self.palm_flat(world, wrist, front, side) {
                posture.set(wrist, o);
            }
        }
    }

    /// The posture that holds `pose`, the hands' places on the edge at `wrists`.
    fn over_pose(&self, world: &World, pose: &Pose, wrists: [DVec3; 2]) -> Posture {
        let mut posture = Posture::default();
        // How a segment has turned since standing upright.
        let turned = |s: Segment| {
            let now = self.body(s).and_then(|b| world.pose(b)).map_or(DQuat::IDENTITY, |p| p.rotation);
            now * self.spawned.get(s.index()).copied().unwrap_or_default().inverse()
        };
        let front = self.facing();
        let left = DVec3::Y.cross(front);
        let [ahead, up] = pose.hands;
        // Drifting to a side, the hands reach that way and so push the body back.
        let [l, r] = wrists;
        let drift = (self.centre_of_mass(world).0 - (l + r) * 0.5).dot(left);
        let aside = left * det::clamp(STEERS * drift, -STEERED, STEERED);
        self.arms_to(world, wrists.map(|w| w + front * ahead + DVec3::Y * up + aside), &mut posture);
        let pelvis = turned(Segment::Pelvis);
        let sole = DQuat::from_axis_angle(left, pose.toes);
        let [tilt, round, bend] = pose.legs;
        for (leg, side) in [(Leg::of(0), 1.0), (Leg::of(1), -1.0)] {
            let out = front * det::cos(round) + left * (side * det::sin(round));
            let thigh = DVec3::NEG_Y * det::cos(tilt) + out * det::sin(tilt);
            posture.set(leg.hip, self.child_toward(world, leg.hip, pelvis * thigh).unwrap_or_default());
            posture.set(leg.knee, self.knee_offset(leg, bend).unwrap_or_default());
            let foot = self.spawned.get(leg.foot.index()).copied().unwrap_or_default();
            if let Some(o) = self.foot_offset(world, leg, turned(leg.ankle.parent()) * sole * foot) {
                posture.set(leg.ankle, o);
            }
        }
        let trunk = DQuat::from_axis_angle(left, pose.trunk);
        posture.set(Joint::Lumbar, self.upright.inverse() * trunk * self.upright);
        posture
    }
}
