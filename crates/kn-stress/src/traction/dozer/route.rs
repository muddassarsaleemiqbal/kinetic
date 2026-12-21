//! The dozer's operator: T3's cycle of legs (push, back off, out aside, past the heap, back in, turn about) as points
//! to reach, each driven by facing it and going, as a crawler's driver steers by the tracks' speeds.

use kn_math::DVec3;

use crate::terrain::dozer::{BACK, BACKING, PASS, PUSH, PUSHING, SIDE, TRAVEL, TURN, wrap};

/// The heading error, rad, past which the operator turns on the spot before going on.
const ALIGN: f64 = 0.15;
/// How near the point, m, counts as there; and how near the last heading, rad.
const NEAR: f64 = 0.25;
const SQUARE: f64 = 0.02;
/// The time constant the heading is steered to, s, and the speed's change most a second, m/s².
const STEER: f64 = 1.0;
const ACCELERATION: f64 = 0.5;
/// A push that has gained less than this speed, m/s, while asked for more for this long, s, has stalled: the blade's
/// load is past what the tracks' grousers can shear, and the operator backs off from where it stands rather than spin
/// the tracks into the ground.
const CREEP: f64 = 0.05;
const STALL: f64 = 1.0;

/// Where the operator is in the cycle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Route {
    /// The lane's middle line, z.
    pub line: f64,
    /// The leg under way: push, back off, out aside, past the heap, back in, turn about.
    pub leg: u32,
    /// Which way it pushes: `1` along x, `-1` against it.
    pub way: f64,
    /// The hull's x where this push began.
    pub anchor: f64,
    /// The speed asked of the tracks last step, m/s along the heading.
    pub speed: f64,
    /// Where the hull was last step, x.
    pub last: f64,
    /// How long this push has crept, s.
    pub crept: f64,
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
        Self { line, leg: 0, way: 1.0, anchor: 0.0, speed: 0.0, last: 0.0, crept: 0.0 }
    }

    /// Whether the blade works on this leg.
    #[must_use]
    pub fn pushing(&self) -> bool {
        self.leg == 0
    }

    /// The leg's point (x, z), its speed, and whether it is driven backward.
    fn goal(&self) -> (f64, f64, f64, bool) {
        let (s, a, l) = (self.way, self.anchor, self.line);
        let end = a + s * PUSH;
        match self.leg {
            0 => (end, l, PUSHING, false),
            1 => (end - s * BACK, l, BACKING, true),
            2 => (end - s * BACK, l + SIDE, TRAVEL, false),
            3 => (end + s * PASS, l + SIDE, TRAVEL, false),
            _ => (end + s * PASS, l, TRAVEL, false),
        }
    }

    /// The ask for the coming step `h` long of a hull at `position` heading `heading` (rad, from x toward −z), moving
    /// the cycle on where the leg is done.
    pub fn ask(&mut self, position: DVec3, heading: f64, h: f64) -> Ask {
        self.stalled(position.x, h);
        let last = self.leg >= 5;
        let (x, z, speed, back) = self.goal();
        let to = DVec3::new(x - position.x, 0.0, z - position.z);
        let dist = to.length();
        let pi = core::f64::consts::PI;
        let facing = if self.way > 0.0 { 0.0 } else { pi };
        let wanted = if last { facing + pi } else { libm::atan2(-to.z, to.x) + if back { pi } else { 0.0 } };
        let error = wrap(wanted - heading);
        let done = if last { error.abs() < SQUARE } else { dist < NEAR };
        if done {
            if last {
                self.leg = 0;
                self.way = -self.way;
                self.anchor = position.x;
            } else {
                self.leg += 1;
            }
            return self.ask(position, heading, h);
        }
        let yaw = (error / STEER).clamp(-TURN, TURN);
        let go = if last || error.abs() > ALIGN { 0.0 } else { speed.min(dist) * if back { -1.0 } else { 1.0 } };
        let step = ACCELERATION * h;
        self.speed = go.clamp(self.speed - step, self.speed + step);
        Ask { speed: self.speed, yaw }
    }

    /// Ends a push that has stalled where the hull stands at `x`, a step `h` after the last.
    fn stalled(&mut self, x: f64, h: f64) {
        let gained = (x - self.last) * self.way / h.max(f64::MIN_POSITIVE);
        self.last = x;
        let pressing = self.leg == 0 && self.speed > 2.0 * CREEP;
        self.crept = if pressing && gained < CREEP { self.crept + h } else { 0.0 };
        if self.crept >= STALL {
            self.crept = 0.0;
            self.speed = 0.0;
            self.anchor = x - self.way * PUSH;
            self.leg = 1;
        }
    }
}
