//! The dozer's operator: T3's cycle of legs (push, back off, out aside, past the heap, back in, turn about) as points
//! to reach, each driven by facing it and going, as a crawler's driver steers by the tracks' speeds.
//!
//! His other hand is on the blade. He carries it just over the ground ahead of it, as it rises and falls. A heap too big
//! to go at once he takes in bites from one side across, with only part of the blade in it, each pushed to the lane's end and
//! backed away from; and when he feels the tracks slip he raises the blade a little, so what is over his grip stays under the
//! edge. Raising it as far as it takes to go through the middle of the heap was tried first: his tracks packed what he left into
//! a road, higher at each push, and he drove off its end (`docs/decisions.md` §664). Once all his bites are pushed he goes
//! round to the other side.

use kn_math::DVec3;

use crate::terrain::dozer::{BACK, BACKING, PASS, PUSH, PUSHING, SIDE, TRAVEL, TURN, wrap};

/// The heading error, rad, within which the operator sets off on a leg; and the one past which, under way, he stops to turn
/// on the spot. Between them he steers as he goes: a crawler turns more easily rolling than standing.
const ALIGN: f64 = 0.15;
const ASTRAY: f64 = 0.7;
/// How near the point, m, counts as there; and how near the last heading, rad.
const NEAR: f64 = 0.25;
const SQUARE: f64 = 0.02;
/// The time constant the heading is steered to, s, and the speed's change most a second, m/s².
const STEER: f64 = 1.0;
const ACCELERATION: f64 = 0.5;
/// A push that has gained less than this speed, m/s, while asked for more, or whose tracks have slipped more than
/// [`SPINS`], for this long, s, has stalled: the blade's load is past what the tracks' grousers can shear, and the operator
/// backs off from where it stands rather than spin the tracks into the ground.
const CREEP: f64 = 0.05;
const STALL: f64 = 1.0;
const SPINS: f64 = 0.6;
/// The blade's edge over the tracks' bottom, m, as it is built, and on the legs it does not work on; and how far over the
/// ground ahead of it he carries it as it pushes: he moves the heap and leaves the ground.
pub(super) const DOWN: f64 = 0.15;
const UP: f64 = 0.7;
pub(super) const OVER: f64 = 0.02;
/// His pushes' lines run from this far aside of the lane's middle line, m, to as far on its other side. Each takes a slice
/// of the heap this wide, m, the rest of the blade over ground he has cleared; where he stalls he comes back two of the
/// narrowest further out, and takes half as much from there on. How far back from the place his pushes start at he backs, to come to the next one
/// straight.
pub(super) const ASIDE: f64 = 3.4;
const SLICE: f64 = 1.2;
const NARROW: f64 = 0.3;
const RUN_UP: f64 = 6.0;
/// How far ahead on a push's line he steers for, m.
const SIGHT: f64 = 6.0;
/// The tracks' slip he starts to raise the blade at and raises it fastest from, and the slip under which he lets it
/// down; the blade's speed then, up and down, m/s. A crawler pulls its best at 10 to 20 % (Wong, *Theory of Ground
/// Vehicles*, 4th ed., 2008, ch. 4).
const SLIPS: [f64; 2] = [0.15, 0.3];
const GRIPS: f64 = 0.1;
const RAISES: f64 = 0.5;
const LOWERS: f64 = 0.1;
/// How high he raises it at most for his grip, m; past that he gives the push up when it stalls. And the end of a push where
/// he adds to what he has brought there rather than going over it, m.
const MOST: f64 = 0.35;
const TAIL: f64 = 8.0;

/// Where the operator is in the cycle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Route {
    /// The lane's middle line, z.
    pub line: f64,
    /// The leg under way: push, back off, out aside, past the heap, back in, turn about.
    pub leg: u32,
    /// Which way it pushes: `1` along x, `-1` against it.
    pub way: f64,
    /// The hull's x where this side's pushes begin, and where the last one ended.
    pub anchor: f64,
    /// Where it ended.
    pub end: f64,
    /// The speed asked of the tracks last step, m/s along the heading, and whether it has set off on this leg.
    pub speed: f64,
    /// Whether it has.
    pub off: bool,
    /// How long this push has crept, s.
    pub crept: f64,
    /// The blade's height asked, m over the tracks' bottom, and how far he has raised it off the ground for his grip.
    pub blade: f64,
    /// That rise.
    pub rise: f64,
    /// The line of the push he is at, from the lane's middle line, m, past the last once all are pushed; and the width of
    /// the slice of the heap it takes, m.
    pub aside: f64,
    /// That slice.
    pub slice: f64,
    /// The line of his last push, which he backs away along.
    pub from: f64,
}

/// The machine as its operator has it under him.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Seen {
    /// The hull's place, and its heading, rad, from x toward −z.
    pub position: DVec3,
    /// That heading.
    pub heading: f64,
    /// The hull's speed along its heading, and its tracks', m/s.
    pub speed: f64,
    /// The tracks'.
    pub belts: f64,
    /// The blade's edge over the tracks' bottom, m, and where he wants it, by the ground ahead of it.
    pub blade: f64,
    /// Where he wants it.
    pub grade: f64,
}

/// What the operator asks for one step: speed along the heading (m/s, negative backing) and yaw rate (rad/s).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ask {
    /// Speed along the heading, m/s, negative backing.
    pub speed: f64,
    /// Yaw rate, rad/s, from x toward −z.
    pub yaw: f64,
}

impl Route {
    /// A route in the lane along `line`, starting its first push at x = 0.
    #[must_use]
    pub fn new(line: f64) -> Self {
        Self {
            line,
            leg: 0,
            way: 1.0,
            anchor: 0.0,
            end: 0.0,
            speed: 0.0,
            off: false,
            crept: 0.0,
            blade: DOWN,
            rise: 0.0,
            aside: ASIDE,
            slice: SLICE,
            from: ASIDE,
        }
    }

    /// The line of the push he is at, from the lane's middle line, m; `None` once all are pushed.
    fn bite(&self) -> Option<f64> {
        (self.aside >= -ASIDE).then_some(self.aside)
    }

    /// The next push's line: a slice on after one he brought to the end; after one that stalled, back out over what he left
    /// there, and slices half as wide from then on.
    fn slice(&mut self, stalled: bool) {
        self.from = self.aside;
        if stalled {
            self.slice = (0.5 * self.slice).max(NARROW);
            self.aside = (self.aside + 2.0 * NARROW).min(ASIDE + SLICE);
        } else {
            // The last goes along the lane's far side.
            let last = self.aside <= -ASIDE;
            self.aside = if last { f64::NEG_INFINITY } else { (self.aside - self.slice).max(-ASIDE) };
            self.slice = (1.5 * self.slice).min(SLICE);
        }
    }

    /// The leg's point (x, z) from where the hull is along x, its speed, and whether it is driven backward.
    fn goal(&self, x: f64) -> (f64, f64, f64, bool) {
        let (s, a, l) = (self.way, self.anchor, self.line);
        let end = self.end;
        match self.leg {
            0 => (a + s * PUSH, l + self.bite().unwrap_or(0.0), PUSHING, false),
            1 => match self.bite() {
                // Along his own cleared line past the heap, then over to the next.
                Some(aside) => (a - s * RUN_UP, l + if (x - a) * s > 0.0 { self.from } else { aside }, BACKING, true),
                None => (end - s * BACK, l, BACKING, true),
            },
            2 => (end - s * BACK, l + SIDE, TRAVEL, false),
            3 => (end + s * PASS, l + SIDE, TRAVEL, false),
            _ => (end + s * PASS, l + self.bite().unwrap_or(ASIDE), TRAVEL, false),
        }
    }

    /// The ask for the coming step `h` long of the machine as `seen`, moving the cycle on where the leg is done.
    pub fn ask(&mut self, seen: &Seen, h: f64) -> Ask {
        self.work(seen, h);
        let (position, heading) = (seen.position, seen.heading);
        let last = self.leg >= 5;
        let (x, z, speed, back) = self.goal(position.x);
        let mut to = DVec3::new(x - position.x, 0.0, z - position.z);
        if self.leg == 0 {
            // A push goes along its own line: he steers for a point on it a little ahead.
            to.x = to.x.clamp(-SIGHT, SIGHT);
        }
        let dist = to.length();
        let pi = core::f64::consts::PI;
        let facing = if self.way > 0.0 { 0.0 } else { pi };
        let wanted = if last { facing + pi } else { libm::atan2(-to.z, to.x) + if back { pi } else { 0.0 } };
        let error = wrap(wanted - heading);
        let done = match self.leg {
            0 => to.x * self.way < NEAR,
            _ if last => error.abs() < SQUARE,
            _ => dist < NEAR,
        };
        if done {
            self.next(position.x, false);
            return self.ask(seen, 0.0);
        }
        let yaw = (error / STEER).clamp(-TURN, TURN);
        self.off = !last && error.abs() < if self.off { ASTRAY } else { ALIGN };
        let go = if !self.off { 0.0 } else { speed.min(dist) * if back { -1.0 } else { 1.0 } };
        let step = ACCELERATION * h;
        self.speed = go.clamp(self.speed - step, self.speed + step);
        Ask { speed: self.speed, yaw }
    }

    /// The next leg, from where the hull stands at `x`, its push `stalled` or brought to its end.
    fn next(&mut self, x: f64, stalled: bool) {
        self.leg = match self.leg {
            0 => {
                self.end = x;
                self.slice(stalled);
                1
            }
            1 if self.bite().is_some() => {
                self.rise = 0.0;
                0
            }
            leg if leg >= 5 => {
                (self.way, self.anchor) = (-self.way, x);
                (self.aside, self.slice, self.rise) = (ASIDE, SLICE, 0.0);
                0
            }
            leg => leg + 1,
        };
        (self.crept, self.off) = (0.0, false);
    }

    /// The blade's height for the next step `h`, by the tracks' slip; and the end of a push that has stalled.
    fn work(&mut self, seen: &Seen, h: f64) {
        if self.leg != 0 {
            self.blade = UP;
            return;
        }
        let gone = (seen.position.x - self.anchor) * self.way;
        let tail = gone > PUSH - TAIL;
        let slip = if seen.belts > 2.0 * CREEP { 1.0 - seen.speed / seen.belts } else { 0.0 };
        let [starts, most] = SLIPS;
        let rate = if slip > starts && !tail {
            RAISES * ((slip - starts) / (most - starts)).min(1.0)
        } else if slip < GRIPS {
            -LOWERS
        } else {
            0.0
        };
        // His hand goes no further ahead of the blade than a second of its travel.
        self.rise = (self.rise.min((seen.blade - seen.grade).max(0.0) + RAISES) + rate * h).clamp(0.0, MOST);
        self.blade = seen.grade + self.rise;
        let pressing = self.speed > 2.0 * CREEP;
        self.crept = if pressing && (seen.speed < CREEP || slip > SPINS) { self.crept + h } else { 0.0 };
        // While he can still raise the blade he gives it that long again.
        if self.crept >= if self.rise < MOST { 2.0 * STALL } else { STALL } {
            self.speed = 0.0;
            self.next(seen.position.x, true);
        }
    }
}
