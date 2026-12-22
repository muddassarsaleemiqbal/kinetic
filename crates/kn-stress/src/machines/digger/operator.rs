//! The digger's operator: takes the bucket's teeth along a line to where the cycle wants them, its floor at the angle
//! the leg of the cycle asks, and turns that into the levers' flows from the arm's own geometry, as a grade-control
//! computer does. It feels its machine only through its joints' angles and its house's pose.

use kn_math::{DQuat, DVec3};
use kn_physics::Pose;

use super::build::{FOOT, HOUSE_AT};
use super::geometry::{
    self as arm, BUCKET_RANGE, Point, TEETH, boom_ram, bucket_ram, lever, pin, plus, reach, stick_ram,
};

/// The leg of the digging cycle the bucket is on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Leg {
    /// Over to where the pass begins, and down into the open trench behind it.
    #[default]
    Enter,
    /// Through the bank, the floor level.
    Dig,
    /// Up out of the trench and across to where it tips, the bucket curled in.
    Carry,
    /// Tipping: the bucket opened.
    Tip,
    /// A breaker in the bucket's place, held upright: its teeth are the point on its axis as far from its pin as a bucket's.
    Peck,
}

/// The bucket's floor from level on each leg, rad, as the arm's angles count: opened positive, curled in negative.
const CURLED: f64 = -25.0 * core::f64::consts::PI / 180.0;
const OPENED: f64 = 75.0 * core::f64::consts::PI / 180.0;
/// A joint's rate for each radian it is off, 1/s: under twice the arm's own damping times its bounce on its rams' oil
/// (about 2 Hz), past which a rate led by the angle's error feeds the bounce. Each joint's rate at most, rad/s, and how
/// fast its lever moves, rad/s² (a 20 t machine's slewing 11 rpm, its boom up in 3 s, its stick and bucket in about 3
/// s): slew, boom, stick, bucket; and the slew's braking, rad/s².
const GAIN: f64 = 1.6;
const RATES: [f64; 4] = [1.1, 0.5, 0.8, 1.2];
const TOUCH: [f64; 4] = [0.8, 0.6, 1.2, 2.5];
const BRAKING: f64 = 0.4;
/// How far the teeth may lag the point the operator leads them by before he waits for them, m, and how fast the point
/// gathers speed, m/s².
const LAG: f64 = 0.5;
const HASTE: f64 = 1.5;
/// How fast he turns the floor he leads the arm by, rad/s.
const CURLS: f64 = 0.4;
/// How far the house may rock, rad, before he holds the arm still until it settles: 3°.
const ROCKS: f64 = 3.0 * core::f64::consts::PI / 180.0;
/// How slowly he takes the machine to have settled or leaned, s: he does not chase its rocking with the arm.
const SETTLES: f64 = 3.0;

/// The machine as its operator sees it.
#[derive(Clone, Copy, Debug)]
pub struct Seen {
    /// The house's pose.
    pub house: Pose,
    /// The angles of the slewing ring, the boom, the stick and the bucket, rad, as `geometry.rs` counts them.
    pub angles: [f64; 4],
}

/// The operator's place in what they are doing.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct Operator {
    /// The point the teeth are led by, world, and its speed, m/s.
    lead: Option<DVec3>,
    speed: f64,
    /// The slewing ring's height, m, and the house's pitch, rad, as he takes them to be.
    level: Option<[f64; 2]>,
    /// The floor's slope he leads the arm by, rad: level to dig, curled to carry, and while the bucket tips still
    /// curled, so it opens where it hangs.
    floor: f64,
    /// The rates last asked.
    rates: [f64; 4],
}

/// The rates asked of the joints, rad/s, and what each ram's rod must do for them, m/s: boom, stick, bucket.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Asked {
    /// Slew, boom, stick, bucket.
    pub rates: [f64; 4],
    /// The rods' speeds, out positive: the boom's rams, the stick's, the bucket's.
    pub rods: [f64; 3],
}

impl Operator {
    /// The levers for a step of `h` toward `to` at up to `speed` on `leg`, the machine as `seen`.
    pub fn work(&mut self, seen: &Seen, (to, speed, leg): (DVec3, f64, Leg), h: f64) -> Asked {
        let house = self.steady(seen.house, h);
        let (curl, floor) = match leg {
            Leg::Enter | Leg::Dig => (0.0, 0.0),
            Leg::Carry => (CURLED, CURLED),
            Leg::Tip => (OPENED, CURLED),
            Leg::Peck => (plumb(), plumb()),
        };
        self.floor += (floor - self.floor).clamp(-CURLS * h, CURLS * h);
        let teeth = house.transform_point(in_house(&house, seen.angles, self.floor));
        let before = self.lead.unwrap_or(teeth);
        let left = to - before;
        let lag = (before - teeth).length();
        let rock = (pitch(&seen.house) - pitch(&house)).abs();
        let most = (speed * (1.0 - lag / LAG) * (1.0 - rock / ROCKS).max(0.0))
            .max(0.0)
            .min(libm::sqrt(2.0 * HASTE * left.length()));
        self.speed = most.min(self.speed + HASTE * h);
        let lead = before + left.normalize_or_zero() * (self.speed * h).min(left.length());
        self.lead = Some(lead);
        let aim = |lead: DVec3| aims(&house, seen.angles, lead, (self.floor, curl));
        let (from, to) = (aim(before), aim(lead));
        let braked = |off: f64| off.signum() * (GAIN * off.abs()).min(libm::sqrt(2.0 * BRAKING * off.abs()));
        for (k, rate) in self.rates.iter_mut().enumerate() {
            let pick = |a: &[f64; 4]| a.get(k).copied().unwrap_or(0.0);
            let off = pick(&to) - pick(&seen.angles);
            let lead = (pick(&to) - pick(&from)) / h;
            let want = if k == 0 { braked(wrapped(off)) } else { GAIN * off };
            let (most, touch) = (pick(&RATES), pick(&TOUCH) * h);
            *rate = (want + wrapped(lead * h) / h).clamp(-most, most).clamp(*rate - touch, *rate + touch);
        }
        self.asked(seen)
    }

    /// The levers for a step of `h` with a person's hands on them: each −1 to 1 of its joint's fastest. What the
    /// operator was doing is forgotten.
    pub fn by_hand(&mut self, seen: &Seen, hands: [f64; 4], h: f64) -> Asked {
        for ((rate, hand), (most, touch)) in self.rates.iter_mut().zip(hands).zip(RATES.iter().zip(TOUCH)) {
            *rate = (hand.clamp(-1.0, 1.0) * most).clamp(*rate - touch * h, *rate + touch * h);
        }
        (self.lead, self.speed, self.level) = (None, 0.0, None);
        self.asked(seen)
    }

    /// The rates now asked, with the rods' speeds for them.
    fn asked(&self, seen: &Seen) -> Asked {
        let ([_, r1, r2, r3], [_, boom, stick, bucket]) = (self.rates, seen.angles);
        let rods = [lever(boom_ram, boom) * r1, lever(stick_ram, stick) * r2, lever(bucket_ram, bucket) * r3];
        Asked { rates: self.rates, rods }
    }

    /// The house as he takes it to stand: where it is, turned as it is, but at the height and the pitch it has had of
    /// late.
    fn steady(&mut self, house: Pose, h: f64) -> Pose {
        let ahead = house.rotation * DVec3::X;
        let now = [house.position.y, libm::asin(ahead.y.clamp(-1.0, 1.0))];
        let k = h / (SETTLES + h);
        let [height, pitch] = match self.level {
            Some([y, p]) => [y + k * (now[0] - y), p + k * (now[1] - p)],
            None => now,
        };
        self.level = Some([height, pitch]);
        let yaw = DQuat::from_rotation_y(libm::atan2(-ahead.z, ahead.x));
        let position = DVec3::new(house.position.x, height, house.position.z);
        Pose::new(position, yaw * DQuat::from_rotation_z(pitch))
    }

    /// The point the teeth are led by.
    #[must_use]
    pub const fn lead(&self) -> Option<DVec3> {
        self.lead
    }
}

/// The floor's slope with the line from the bucket's pin to its teeth plumb, as a breaker is held, rad.
fn plumb() -> f64 {
    -core::f64::consts::FRAC_PI_2 - arm::level()
}

/// `a` within half a turn of nought.
#[must_use]
pub fn wrapped(a: f64) -> f64 {
    libm::remainder(a, core::f64::consts::TAU)
}

/// The house's pitch, rad, its nose up positive.
fn pitch(house: &Pose) -> f64 {
    libm::asin((house.rotation * DVec3::X).y.clamp(-1.0, 1.0))
}

/// Where the teeth would be, in the frame of the house at `house`, with the arm at `[_, boom, stick, _]` and the floor
/// at `floor` from level.
fn in_house(house: &Pose, [_, boom, stick, _]: [f64; 4], floor: f64) -> DVec3 {
    let [x, y] = plus(pin([boom, stick]), arm::turned(TEETH, floor - pitch(house)));
    FOOT - HOUSE_AT + DVec3::new(x, y, 0.0)
}

/// The angles that put the bucket's pin where the teeth would be at `lead`, world, with the floor at `floor` from level,
/// and turn the floor to `curl`, from the house at `house` with its ring at `slew`.
fn aims(house: &Pose, [slew, ..]: [f64; 4], lead: DVec3, (floor, curl): (f64, f64)) -> [f64; 4] {
    let there = house.inverse().transform_point(lead) + HOUSE_AT;
    let forward = libm::hypot(there.x, there.z) - FOOT.x;
    let teeth = arm::turned(TEETH, floor - pitch(house));
    let want: Point = plus([forward, there.y - FOOT.y], [-teeth[0], -teeth[1]]);
    let [to_boom, to_stick] = reach(want);
    let bucket = arm::level() + curl - pitch(house) - to_boom - to_stick;
    [slew + libm::atan2(-there.z, there.x), to_boom, to_stick, bucket.clamp(BUCKET_RANGE[0], BUCKET_RANGE[1])]
}
