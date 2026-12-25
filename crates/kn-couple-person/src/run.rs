//! Running (`person-body-balance.md` §2.1; `docs/decisions.md` §1265): one foot at a time, and none between.
//!
//! - **The stance** ([`push`]). The leg pushes the body up as a spring does: the push rises and falls over the contact time so
//!   that the body leaves the ground with the speed its flight needs, asked again each step from where the body is, and it
//!   points from under the foot at the centre of mass, so it does not tip the body (Raibert, *Legged Robots That Balance*,
//!   1986), but for what rights the trunk. It is given through the joints' own torques ([`crate::statics`]), and it is no more
//!   than they can carry.
//! - **The flight.** The foot that comes down next is placed half a stance's travel ahead of the centre of mass, further ahead
//!   by what the body runs too fast and nearer by what it runs too slow (Raibert's neutral point), which is what sets the
//!   speed.
//! - **The arms** swing against the legs.
//! - **Setting off, stopping and turning.** They set off walking, and the next foot that lifts begins the run. Slowed to a walk's speed, it stops with a capture step ([`crate::step`]).
//!   It turns no faster than its feet can push it round. One who tips too far, or sinks, falls ([`crate::fall`]).

mod push;

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::fall::State;
use kn_person_balance::lipm::{G, Stance};
use kn_person_body::{Joint, Segment};
use kn_person_motion::gait::{Ground, Running};
use kn_physics::World;
use kn_units::MetersPerSecond;

use crate::hold::Posture;
use crate::leg::Leg;
use crate::rig::Person;
use crate::step::{Gait, Phase, flat, minimum_jerk};
use crate::walk::turn::between;

use push::Push;

/// A foot in the air: how long since it left the ground, s, and its ankle then, world.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Air {
    t: f64,
    from: DVec3,
}

/// A run under way.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Run {
    /// The speed it is set to now, on its way to the one asked, m/s.
    speed: f64,
    /// The foot that pushes; none in flight.
    push: Option<Push>,
    /// The foot that comes down next, or stands.
    next: usize,
    air: [Air; 2],
    /// The ground's height under the last foot that stood, and how much higher it is under the next.
    ground: f64,
    rise: f64,
    /// How much nearer the centre of mass than its neutral point the foot is placed to hold the speed, m.
    trim: f64,
    footfalls: u32,
    /// How fast what they last stood on goes, world, m/s: the run is over it.
    #[serde(default)]
    pub(crate) over: DVec3,
}

impl Run {
    /// The same run with its places on the ground moved: each `by` where it is now, and `up` higher, m.
    pub(crate) fn moved(self, by: impl Fn(DVec3) -> DVec3, up: f64) -> Self {
        Self { air: self.air.map(|a| Air { from: by(a.from), ..a }), ground: self.ground + up, ..self }
    }
}

/// The body as it runs: its centre of mass, its velocity over the ground and its heading, world.
#[derive(Clone, Copy, Debug)]
struct Body {
    at: DVec3,
    v: DVec3,
    heading: DVec3,
}

// The numbers below without a source of their own are what a search over runs at 2.4, 3.8 and 5.2 m/s came to (§1265).
/// How fast the set speed changes, m/s², and how far it goes ahead of the body's own, m/s.
const GAINS: f64 = 2.0;
const AHEAD: f64 = 0.9;
/// How far the foot is placed ahead for each m/s too fast along the heading and across it, s, and the most of it, m.
const PLACES: f64 = 0.14;
const PLACES_ACROSS: f64 = 0.089;
const MOST_PLACED: f64 = 0.3;
/// How fast the offset that a steady speed needs is learnt, 1/s, and the most of it, m.
const LEARNS: f64 = 0.098;
const LEARNT: f64 = 0.25;
/// Half the distance between the feet's lines, m.
const NARROW: f64 = 0.017;
/// How far ahead of the ankle the middle of the push is, m.
const MIDDLE: f64 = 0.166;
/// The centre of mass's height leaving the ground, over standing.
const LEAVES: f64 = 0.926;
/// The trunk's lean ahead, rad.
const LEAN: f64 = 0.22;
/// How high the ankle is carried over its way, m, and more per m/s over 2.
const CARRIED: (f64, f64) = (0.134, 0.05);
/// How far behind a moving aim a swinging leg's drives are, s: `2 / ω` of a critically damped drive at 6 Hz is 0.053.
const LAGS: f64 = 0.063;
/// The arms' swing for each metre of the leg's, rad/m, how far behind straight down they hang, rad, and the elbow's bend.
const ARMS: (f64, f64, f64) = (1.3, 0.1, 1.45);
/// The speed under which a run that stops becomes a walk, m/s (estimate; 1.3 and 2.0 fell more often).
const STOPS: f64 = 1.7;
/// The footfalls (the first is the step that ends the run) they then walk before they stop, and at what speed, m/s: a run's own last step stops too far ahead of the
/// body or too near it, and 1 stop in 6 fell back or went on in small steps till it fell (tried, §1265).
const SLOWS: u32 = 1;
const SLOWED: f64 = 0.9;
/// The walk that takes them over steps and edges, m/s: PER-05's.
const CLIMBS: MetersPerSecond = MetersPerSecond::new(0.6);
/// The walk that leads into a run, m/s, and its footfalls before the run begins.
const WALKS: MetersPerSecond = MetersPerSecond::new(1.3);
const STEPS: u32 = 1;
/// The push across the heading that a turn takes, m/s² (estimate: a quarter of the weight), and the fastest turn, rad/s.
const TURNS: (f64, f64) = (2.5, 1.5);
/// How much sooner than they need to stop they begin to for a step or an edge, m: a run ends in a walking step or two, and stopped any nearer these caught
/// on it (tried with nothing, 0.5, 1 and 1.5 m, §1226).
const ROOM: f64 = 1.0;
/// How far ahead they look, m, besides what they take to stop in, how close together, m, and the steepest slope between two looks that is still a slope (a third
/// of a stair's riser over a boot's length; estimates).
const SEES: f64 = 3.0;
const PROBE: f64 = 0.25;
const PROBES: u32 = 60;
/// How far behind them, m: a step they have not quite left is still under their rear foot.
const BEHIND: f64 = 0.75;
const EDGE: f64 = 0.4;
/// Tipped further than this from upright, rad, or lower than this over its standing height, the body falls (estimates).
const TIPS: f64 = 0.9;
const SINKS: f64 = 0.65;

/// How the ground lies along the way: its grade over the next [`SEES`] m, and whether it is even as far as they need to stop
/// in, with no edge steeper than [`EDGE`] over any [`PROBE`] of it.
fn lies(body: &Body, ground: &impl Ground) -> (f64, bool) {
    let height = |d: f64| {
        let p = body.at + body.heading * d;
        ground.height(p.x, p.z)
    };
    let along = body.v.dot(body.heading);
    let stops = SEES + ROOM + 0.5 * along * along / GAINS;
    let edge = (0..PROBES)
        .map(|k| f64::from(k) * PROBE - BEHIND)
        .take_while(|d| *d < stops)
        .any(|d| (height(d + PROBE) - height(d)).abs() > EDGE * PROBE);
    ((height(SEES) - height(0.0)) / SEES, !edge)
}

impl Person {
    /// The posture that runs the person along `heading` (horizontal unit vector, world) at `speed` over `ground` (its
    /// height under any point, world), or brings them to a stand at speed zero; moves the run on by one step of the world.
    /// A run is for [`kn_person_motion::gait::SLOWEST_RUN`] and faster: under it they walk ([`Self::walking_posture`]).
    #[must_use]
    pub fn running_posture(
        &mut self,
        world: &World,
        heading: DVec3,
        speed: MetersPerSecond,
        ground: &impl Ground,
    ) -> Posture {
        self.at_one_look(world, |person| person.runs(world, heading, speed, ground))
    }

    fn runs(&mut self, world: &World, heading: DVec3, speed: MetersPerSecond, ground: &impl Ground) -> Posture {
        let toward = flat(heading).normalize_or(DVec3::X);
        if self.is_out() {
            self.run = None;
            return self.balance_posture(world, toward);
        }
        let Some(mut run) = self.run else {
            return self.setting_off(world, toward, speed, ground);
        };
        self.read_blows(world);
        self.goes_along(world);
        let dt = world.settings().step.value();
        run = self.run.unwrap_or(run);
        if let Some((_, v, _)) = self.under_the_ankles(world) {
            run.over = v;
        }
        let (at, v) = self.centre_of_mass(world);
        let v = v - run.over;
        if self.tips(world, at.y - run.ground) {
            self.stop_running();
            return self.balance_posture(world, toward);
        }
        let (pushes, fastest) = TURNS;
        let most = det::min(pushes / det::max(flat(v).length(), 0.1), fastest) * dt;
        // One who stops stops along the way they go, and turns once they stand.
        let toward = if speed.value() > 0.0 { toward } else { self.facing() };
        self.face(det::clamp(between(self.facing(), toward), -most, most));
        let body = Body { at, v, heading: self.facing() };
        let along = v.dot(body.heading);
        let (grade, even) = lies(&body, ground);
        // Where steps or edges lie ahead they stop, and go on walking.
        let asked = if even { det::min(speed.value(), Running::fastest(grade).value()) } else { 0.0 };
        let aim = det::min(det::max(asked, 0.0), det::max(along, 0.0) + AHEAD);
        run.speed += det::clamp(aim - run.speed, -GAINS * dt, GAINS * dt);
        run.trim = det::clamp(run.trim + LEARNS * (run.speed - along) * dt, -LEARNT, LEARNT);
        let step = Running::at(MetersPerSecond::new(run.speed));
        let landed = self.touches_and_lifts(world, &mut run, &step);
        if landed && asked < STOPS && run.speed < STOPS && along < STOPS {
            self.stop_running();
            self.walks_on(world, 1 - run.next, body.heading, along, ground);
            return self.standing_posture(world, body.heading);
        }
        let mut posture = Posture { gravity: Some(DVec3::ZERO), ..Posture::default() };
        self.carry_legs(world, &mut run, (&step, &body), ground, &mut posture);
        if let Some(p) = run.push.as_mut() {
            self.push_on(world, (p, run.ground, run.rise), &step, &body, &mut posture);
            p.t += dt;
        }
        self.swing_arms(world, body.heading, &mut posture);
        self.run = Some(run);
        posture
    }

    /// Whether a run is under way.
    #[must_use]
    pub fn is_running(&self) -> bool {
        self.run.is_some()
    }

    /// The run is over: the balance laws take the body as it is.
    fn stop_running(&mut self) {
        (self.run, self.leap) = (None, None);
        self.support.starts_again();
        self.gait = Gait::Standing;
        self.ankle_torques = [None; 2];
        self.senses.forget();
    }

    /// Whether the body, its centre of mass `height` over the ground, has tipped or sunk too far to run on.
    fn tips(&self, world: &World, height: f64) -> bool {
        let up = self.pose_of(world, Segment::Torso).zip(self.spawned.get(Segment::Torso.index()));
        let tilt = up.map_or(1.0, |(now, stood)| (now * stood.inverse() * DVec3::Y).y);
        tilt < det::cos(TIPS) || height < SINKS * Stance::of(&self.layout).height.value()
    }

    /// Standing, they set off walking; walking, the next foot that lifts begins the run.
    fn setting_off(&mut self, world: &World, heading: DVec3, speed: MetersPerSecond, ground: &impl Ground) -> Posture {
        // Before a step or an edge a run comes to a stand first.
        let halts = self.walk.is_some_and(|w| w.after_run) && {
            let (at, v) = self.centre_of_mass(world);
            !lies(&Body { at, v: v - self.support.velocity, heading }, ground).1
        };
        let speed = if halts { MetersPerSecond::new(0.0) } else { speed };
        if speed.value() <= 0.0 {
            let stands = self.gait == Gait::Standing && self.fall_state() == State::Standing && self.leap.is_none();
            // Out of a run they walk a few steps, straight on, and stop from those.
            let slows = self.walk.is_some_and(|w| w.after_run && w.refused.is_none() && w.footfalls < SLOWS);
            return if slows {
                self.walking_posture(world, self.facing(), MetersPerSecond::new(SLOWED), ground)
            } else if self.walk.is_some() || self.is_turning() || stands {
                self.walking_posture(world, heading, speed, ground)
            } else {
                self.balance_posture(world, self.facing())
            };
        }
        if self.walk.is_none() && (self.gait != Gait::Standing || self.fall_state() != State::Standing) {
            return self.balance_posture(world, heading);
        }
        let (at, v) = self.centre_of_mass(world);
        let v = v - self.support.velocity;
        let even = lies(&Body { at, v, heading }, ground).1;
        let posture = self.walking_posture(world, heading, if even { WALKS } else { CLIMBS }, ground);
        if let Gait::Swinging(sw) = self.gait
            && sw.phase == Phase::Tuck
            && sw.aloft
            && self.footfalls() >= STEPS
            && even
        {
            let along = v.dot(heading);
            self.begin_run((1 - sw.side, sw.ground), Air { t: sw.t, from: sw.from }, along);
        }
        posture
    }

    /// The run begins on foot `side`, on ground at `ground`, the other in the air.
    fn begin_run(&mut self, (side, ground): (usize, f64), air: Air, speed: f64) {
        self.stop_running();
        (self.lean, self.walk, self.rise) = (0.0, None, None);
        let push = Some(Push::new(side, Running::at(MetersPerSecond::new(speed)).aerial.value(), false));
        self.run = Some(Run {
            speed,
            push,
            next: side,
            air: [air; 2],
            ground,
            rise: 0.0,
            trim: 0.0,
            footfalls: 0,
            over: self.support.velocity,
        });
    }

    /// The foot that has pushed its time leaves the ground, and the one that comes down begins to push. Whether one has.
    fn touches_and_lifts(&mut self, world: &World, run: &mut Run, step: &Running) -> bool {
        let contact = step.contact.value();
        let touching = |s: usize| self.ground_under(world, Leg::of(s).foot).is_some();
        match run.push {
            Some(p) if p.t >= contact || (p.t > 0.5 * contact && !touching(p.side)) => {
                run.next = 1 - p.side;
                if let (Some(a), Some(from)) = (run.air.get_mut(p.side), self.ankle(world, Leg::of(p.side).ankle)) {
                    *a = Air { t: 0.0, from };
                }
                run.push = None;
                false
            }
            None if touching(run.next) && run.air.get(run.next).is_some_and(|a| a.t > 0.5 * contact) => {
                let leap = self.leaps_running();
                run.push = Some(Push::new(run.next, leap.unwrap_or(step.aerial).value(), leap.is_some()));
                run.ground = self.ground_height(world, run.next);
                run.footfalls = run.footfalls.saturating_add(1);
                true
            }
            _ => false,
        }
    }

    /// The legs in the air on their way to where they come down.
    fn carry_legs(
        &self,
        world: &World,
        run: &mut Run,
        (step, body): (&Running, &Body),
        ground: &impl Ground,
        posture: &mut Posture,
    ) {
        let (contact, aerial) = (step.contact.value(), step.aerial.value());
        // Until the next foot comes down: what is left of the push and the flight, or the fall to its height.
        let left = match run.push {
            Some(p) => det::max(contact - p.t, 0.0) + p.aerial,
            None => {
                let down = LEAVES * Stance::of(&self.layout).height.value() + run.ground + run.rise;
                let v = body.v.y;
                (v + det::sqrt(det::max(v * v + 2.0 * G * (body.at.y - down), 0.0))) / G
            }
        };
        let dt = world.settings().step.value();
        for side in [0, 1] {
            let pushing = run.push.map(|p| p.side);
            if pushing == Some(side) {
                continue;
            }
            // The leg that has just pushed waits for the other's stance too.
            let first = side == run.next || pushing.is_some();
            let left = if first { left } else { left + contact + aerial };
            let place = self.carry_leg(world, run, (side, left), (contact, body), ground, posture);
            if first {
                run.rise = place.y - run.ground;
            }
            if let Some(a) = run.air.get_mut(side) {
                a.t += dt;
            }
        }
    }

    /// The leg `side`, `left` s before it comes down for `contact`; where its sole will.
    fn carry_leg(
        &self,
        world: &World,
        run: &Run,
        (side, left): (usize, f64),
        (contact, body): (f64, &Body),
        ground: &impl Ground,
        posture: &mut Posture,
    ) -> DVec3 {
        let (leg, heading) = (Leg::of(side), body.heading);
        let across = DVec3::Y.cross(heading);
        let out = if side == 0 { NARROW } else { -NARROW };
        let (v, off) = (flat(body.v), flat(body.v) - heading * run.speed);
        let ahead = det::clamp(PLACES * off.dot(heading) - run.trim, -MOST_PLACED, MOST_PLACED) - MIDDLE;
        let mut place = flat(body.at)
            + v * (left + 0.5 * contact)
            + heading * ahead
            + across * (PLACES_ACROSS * off.dot(across) + out);
        place.y = ground.height(place.x, place.z);
        let Some(air) = run.air.get(side) else { return place };
        let ankle = place + DVec3::Y * self.sole_plan().ankle.value();
        // The drives follow a moving aim by [`LAGS`]: it is taken as far on, and from where the hip will be by then.
        let s = det::min((air.t + LAGS) / det::max(air.t + left, 1e-3), 1.0);
        let height = CARRIED.0 + CARRIED.1 * det::max(run.speed - 2.0, 0.0);
        let at = air.from.lerp(ankle, minimum_jerk(s)) + DVec3::Y * (height * 4.0 * s * (1.0 - s)) - v * LAGS;
        if let Some((hip, knee)) = self.bend_to(world, leg, at).and_then(|b| self.bend_offsets(world, leg, b)) {
            posture.set(leg.hip, hip);
            posture.set(leg.knee, knee);
        }
        let sole = self.spawned.get(leg.foot.index()).copied();
        if let Some(q) = sole.and_then(|q| self.foot_offset(world, leg, q)) {
            posture.set(leg.ankle, q);
        }
        if let Some(f) = posture.free.get_mut(side) {
            *f = true;
        }
        place
    }

    /// Each arm swings with the other side's leg.
    fn swing_arms(&self, world: &World, heading: DVec3, posture: &mut Posture) {
        let sides = [(Joint::ShoulderLeft, Joint::ElbowLeft), (Joint::ShoulderRight, Joint::ElbowRight)];
        for (side, (shoulder, elbow)) in sides.into_iter().enumerate() {
            let leg = Leg::of(1 - side);
            let (Some(hip), Some(ankle)) = (self.anchor(world, leg.hip), self.ankle(world, leg.ankle)) else {
                continue;
            };
            let ahead = (ankle - hip).dot(heading);
            for (joint, by) in [(shoulder, ARMS.0 * ahead - ARMS.1), (elbow, ARMS.2)] {
                if let Some(axis) = self.axes.get(joint.index()).and_then(|a| a.first().copied()) {
                    posture.set(joint, DQuat::from_axis_angle(axis, by));
                }
            }
        }
    }

    /// The segment's rotation, world.
    pub(crate) fn pose_of(&self, world: &World, segment: Segment) -> Option<DQuat> {
        Some(world.pose(self.body(segment)?)?.rotation)
    }
}
