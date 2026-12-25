//! Jumping (`person-body-balance.md` §2.4's vault down, §4.1; `person-physiology-camera.md` §5's jump key;
//! `docs/decisions.md` §1267).
//!
//! - **Standing**, they dip ([`crate::crouch`]'s posture, quicker), lean toward where they jump, and push off with both legs: a
//!   steady push at the centre of mass that would leave the ground at the speed asked by the time the legs are straight, and no
//!   more than the hips, knees and ankles carry. So how high they get is their own strength's doing.
//! - **In the air and down** it is a drop ([`crate::land`]): the feet reach ahead as far as the body flies on, and the legs
//!   give as they land.
//! - **Running**, the next foot that comes down pushes them off into a longer flight, and the run goes on from the other foot
//!   ([`crate::run`]).

use kn_math::{DVec3, det};
use kn_person_balance::fall::State;
use kn_person_balance::lipm::{G, Stance};
use kn_person_body::limits::strength_of;
use kn_person_body::{Joint, Segment};
use kn_physics::World;
use kn_units::{MetersPerSecond, Seconds};

use crate::hold::{DRAWN, Posture};
use crate::land;
use crate::leg::Leg;
use crate::rig::Person;
use crate::statics::Support;
use crate::step::Gait;

/// How far the hips dip before the push, m, and how fast, m/s: a countermovement (estimates).
const DIP: f64 = 0.26;
const DIPS: f64 = 1.0;
/// How far ahead of standing the balance is asked to be in the dip, and the centre of mass ahead of the ankles as the push
/// begins, for each m/s along, s.
const TIPS: f64 = 0.3;
const OVER: f64 = 0.1;
/// The sway they still jump out of, m/s (estimate).
const SWAYS: f64 = 0.05;
/// The share of the legs' length at which they are straight and push no more.
const STRAIGHT: f64 = 0.95;
/// The fastest a standing jump goes along, m/s: asked for more, they tipped too far before the push (tried, §1267).
const ALONG: f64 = 0.5;
/// The push aims at the speed asked over this share, which is what the body has of it off the ground: the legs it lifts have
/// none yet (measured, §1267).
const GETS: f64 = 0.77;
/// The most it aims at, m/s: harder pushes ended in falls (tried, §1267).
const MOST: f64 = 2.3;
/// The least way the push counts on having left, m: nearer the end it would ask for ever more (estimate).
const LEFT: f64 = 0.04;
/// The share of what rights the trunk in a run ([`crate::run`]) that rights it in the push, and how fast the push takes away the
/// body's turning and brings it to its speed along, 1/s (tried, §1267): what turning is left tips them in the air.
const RIGHTS: f64 = 0.5;
const SPINS: f64 = 50.0;
const BRINGS: f64 = 25.0;
/// How unevenly the two legs share the push at most (estimate).
const UNEVEN: f64 = 0.15;
/// The longest the push lasts, s.
const LONGEST: f64 = 0.6;
/// The legs' drives while they push ([`crate::run`]'s).
const GIVES: (f64, f64) = (0.05, 0.0);
/// The fastest a run leaves the ground, m/s: one leg's push (tried, §1267).
const RUNNING: f64 = 0.8;

/// A jump asked for or under way.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Leap {
    /// The speed it leaves the ground at, up and along the heading, m/s.
    up: f64,
    along: f64,
    phase: Phase,
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
enum Phase {
    /// Going down, the hips this low, m.
    Dip(f64),
    /// Pushing, s.
    Push(f64),
    /// The legs straight, the feet on their way off the ground.
    Off,
}

impl Person {
    /// Asks for a jump that leaves the ground at `up` and, from standing, `along` the way they face: `up² / 2g` high. They do
    /// what their legs can of it. Nothing happens off their feet or in a step.
    pub fn jump(&mut self, up: MetersPerSecond, along: MetersPerSecond) {
        let stands = self.gait == Gait::Standing
            && self.fall_state() == State::Standing
            && self.walk.is_none()
            && self.swim.is_none()
            && !self.is_climbing_over();
        if (stands || self.is_running()) && self.leap.is_none() && self.drop.is_none() && !self.is_out() {
            let (up, along) = (det::clamp(up.value(), 0.0, MOST), det::clamp(along.value(), 0.0, ALONG));
            self.leap = Some(Leap { up, along, phase: Phase::Dip(0.0) });
        }
    }

    /// Whether a jump is asked for or under way, up to where they have landed and stand.
    #[must_use]
    pub fn is_jumping(&self) -> bool {
        self.leap.is_some() || self.drop.is_some()
    }

    /// The flight a running jump asked for takes, once.
    pub(crate) fn leaps_running(&mut self) -> Option<Seconds> {
        self.leap.take().map(|leap| Seconds::new(2.0 * det::min(leap.up, RUNNING) / G))
    }

    /// The jump's posture on the ground, moved on by a step of the world; none without one, and once they are off it.
    pub(crate) fn leaping(&mut self, world: &World, heading: DVec3) -> Option<Posture> {
        let leap = self.leap?;
        if self.gait != Gait::Standing || self.walk.is_some() {
            self.leap = None;
            return None;
        }
        let dt = world.settings().step.value();
        self.read_support(world);
        let touching = [0, 1].iter().any(|s| self.ground_under(world, Leg::of(*s).foot).is_some());
        match leap.phase {
            Phase::Dip(low) => {
                let (c, v) = self.centre_of_mass(world);
                // Still swaying from a landing or a step, they stand first.
                if low <= 0.0 && crate::step::flat(v - self.support.velocity).length() > SWAYS {
                    return None;
                }
                let ahead = self.ankles(world).map_or(f64::INFINITY, |a| (c - a).dot(heading));
                let over = OVER * leap.along;
                // They tip first: a body that waits for it at the bottom of the dip sinks on.
                let dips = if ahead < 0.6 * over { 0.2 * DIPS } else { DIPS };
                let low = det::min(low + dips * dt, DIP);
                // The body tips toward where it jumps, over the toes by the time it pushes.
                self.lean = TIPS * leap.along;
                let (posture, ..) = self.crouched_low(world, heading, low, 1.0);
                let tipped = ahead >= over;
                let phase = if low >= DIP && tipped { Phase::Push(0.0) } else { Phase::Dip(low) };
                self.leap = Some(Leap { phase, ..leap });
                Some(posture)
            }
            Phase::Push(t) => {
                let straight = [0, 1].iter().all(|s| self.straightness(world, *s) > STRAIGHT);
                if straight || t > LONGEST || !touching {
                    self.leap = Some(Leap { phase: Phase::Off, ..leap });
                    (self.lean, self.ankle_torques) = (0.0, [None; 2]);
                    return self.leaping(world, heading);
                }
                self.leap = Some(Leap { phase: Phase::Push(t + dt), ..leap });
                Some(self.pushing_off(world, heading, &leap))
            }
            Phase::Off if touching && self.centre_of_mass(world).1.y > 0.0 => {
                Some(self.crouched_in_air(world, heading))
            }
            Phase::Off => {
                (self.leap, self.drop) = (None, Some(land::Phase::Air));
                None
            }
        }
    }

    /// How straight leg `side` is: hip to ankle over its length.
    fn straightness(&self, world: &World, side: usize) -> f64 {
        let leg = Leg::of(side);
        let (Some(hip), Some(ankle), Some((thigh, shank))) =
            (self.anchor(world, leg.hip), self.ankle(world, leg.ankle), self.leg_lengths(leg))
        else {
            return 1.0;
        };
        (hip - ankle).length() / (thigh + shank)
    }

    /// The body's angular momentum about its centre of mass, world, kg·m²/s: its parts' motion past one another.
    fn spin(&self, world: &World) -> DVec3 {
        let (c, v) = self.centre_of_mass(world);
        let of = |s: &Segment| {
            let (body, mass) = (self.body(*s)?, self.layout.segment(*s)?.mass.value());
            Some((world.pose(body)?.position - c).cross(world.velocity(body)?.0 - v) * mass)
        };
        Segment::ALL.iter().filter_map(of).sum()
    }

    /// How the two legs share a push that speeds the body up by `rises`, and the push across, for each newton up, that goes with it:
    /// the body keeps no speed across, and the push does not tip it over sideways where it stands off their middle.
    fn shares(&self, world: &World, heading: DVec3, (c, v): (DVec3, DVec3), rises: f64) -> ([f64; 2], DVec3) {
        let across = heading.cross(DVec3::Y);
        let [Some(l), Some(r)] = [0, 1].map(|s| self.ankle(world, Leg::of(s).ankle)) else {
            return ([0.5; 2], DVec3::ZERO);
        };
        let (l, r) = ((l - c).dot(across), (r - c).dot(across));
        let height = det::max(self.ankles(world).map_or(1.0, |a| c.y - a.y), 0.3);
        let speeds = -BRINGS * v.dot(across) / rises;
        let left = det::clamp((-speeds * height - r) / (l - r), 0.5 - UNEVEN, 0.5 + UNEVEN);
        // What the shares leave of the tipping the push across takes away.
        let pressed = left * l + (1.0 - left) * r;
        ([left, 1.0 - left], across * (-pressed / height))
    }

    /// Both legs push the body up and on.
    fn pushing_off(&self, world: &World, heading: DVec3, leap: &Leap) -> Posture {
        let mut posture = Posture::default();
        let m = Stance::of(&self.layout).mass.value() + self.carried_mass();
        let (c, v) = self.centre_of_mass(world);
        let v = v - self.support.velocity;
        // The steady push that has the speed asked by the time the legs are straight.
        let ankles = self.ankles(world).unwrap_or(c);
        let top =
            Stance::of(&self.layout).height.value() - self.layout.joint(Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
        let leg = self.leg_lengths(Leg::of(0)).map_or(0.0, |(thigh, shank)| thigh + shank);
        let left = det::max(ankles.y + top - (1.0 - STRAIGHT) * leg - c.y, LEFT);
        let aims = det::min(leap.up / GETS, MOST);
        let up = det::max((aims * aims - v.y * v.y) / (2.0 * left), 0.0) * m + m * G;
        // Muscles hold more while they are drawn out than while they shorten.
        let drawn = if v.y < 0.0 { DRAWN } else { 1.0 };
        let mut total = DVec3::ZERO;
        let shares = self.shares(world, heading, (c, v), up / m);
        for side in [0, 1] {
            let leg = Leg::of(side);
            let (Some(ankle), Some(foot), Some(thigh), Some(pelvis)) = (
                self.ankle(world, leg.ankle),
                self.pose_of(world, leg.foot),
                self.pose_of(world, leg.hip.child()),
                self.pose_of(world, leg.hip.parent()),
            ) else {
                continue;
            };
            let holds = DRAWN * strength_of(leg.ankle, self.layout.build).extension.value() / (0.5 * up);
            let level = self.sole_plan().ankle.value();
            // Under the foot where a push at the centre of mass speeds the body up along the heading as much as it needs.
            let rights = self.rights(world, heading, 0.0).unwrap_or(DVec3::ZERO) * RIGHTS - self.spin(world) * SPINS;
            let height = det::max(c.y - ankle.y + level, 0.3);
            let turns = DVec3::Y.cross(rights) / (height * up);
            let speeds = m * BRINGS * (leap.along - v.dot(heading)) / up;
            let ahead = (c - ankle).dot(heading) - (speeds - turns.dot(heading)) * height;
            let reach = Stance::of(&self.layout).foot;
            let ahead = det::clamp(ahead, -reach.behind.value(), det::min(reach.ahead.value(), holds));
            let at = ankle + foot * (DVec3::X * ahead - DVec3::Y * level);
            // At the centre of mass along the heading; across it, straight up the leg's own side.
            let to = c - at;
            let line = heading * (to.dot(heading) / height) + DVec3::Y + turns + shares.1;
            let part = shares.0.get(side).copied().unwrap_or(0.5) * up;
            let push = line * det::min(part, self.carries(world, leg, at, line, drawn));
            total += push;
            if let Some(f) = posture.feet.get_mut(side) {
                *f = Some(Support { at, force: push, twist: 0.0 });
            }
            if let Some(rest) = self.rest.get(leg.hip.index()) {
                posture.set(leg.hip, pelvis.inverse() * thigh * rest.inverse());
            }
            let bent = self.flexion(world, leg.knee).unwrap_or(0.0);
            if let Some(axis) = self.axes.get(leg.knee.index()).and_then(|a| a.first().copied()) {
                posture.set(leg.knee, kn_math::DQuat::from_axis_angle(axis, bent));
            }
            if let Some(q) = self.foot_offset(world, leg, foot) {
                posture.set(leg.ankle, q);
            }
            if let Some(g) = posture.giving.get_mut(side) {
                *g = Some(GIVES);
            }
        }
        posture.gravity = Some(-total / m);
        // The arms swing up with the push.
        for joint in [Joint::ShoulderLeft, Joint::ShoulderRight] {
            if let Some(axis) = self.axes.get(joint.index()).and_then(|a| a.first().copied()) {
                posture.set(joint, kn_math::DQuat::from_axis_angle(axis, 1.2));
            }
        }
        posture
    }
}
