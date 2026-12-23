//! What keeps a trailer from snaking (`tyres-tracks-rail.md` §8.2): friction pads that clasp the tow ball, a car that brakes its wheels one side
//! at a time against the swing and then slows both, and a caravan that puts its own brakes on.
//!
//! - **The pads** resist any turning at the ball by a set torque, however slow. So they take the same bite out of every
//!   swing: a small one dies, and one grown past a certain width is hardly held at all. Grease on the ball takes most of it
//!   (every maker says so: AL-KO, *Caravan chassis handbook*; Knott, *Stabilising coupling head*).
//! - **The car** has no sensor on its ball. It takes a yaw that goes to and fro while its driver steers straight for a trailer's swing,
//!   and brakes the wheels of one side by `K ω` against each, with M. Zanchetta and others' measured gains and their 5,000 N·m at most (*Mechatronics*,
//!   2019, table 2). If it still swings after a second it brakes all four, down to a speed at which the trailer is steady.
//! - **The caravan** feels itself swing and puts its brakes on, gently, which stretches the pair.
//!
//! The pads' torque, what counts as a swing and how hard the last two brake are **estimates**.

use kn_math::det;

/// What the pads resist, N·m, on a clean ball and on a greased one.
const PADS: [f64; 2] = [250.0, 60.0];
/// How fast it must turn for a swing to count, rad/s; how many must follow one another; and within what time each, s.
const SWING: (f64, u32, f64) = (0.015, 3, 1.5);
/// The speed over which a car watches for it, and under which it lets go, m/s: 65 and 50 km/h.
const SPEEDS: [f64; 2] = [18.0, 14.0];
/// Its gain at 60 and at 100 km/h, N·m·s/rad, and the most it asks, N·m.
const GAIN: [f64; 2] = [27.5e3, 23.1e3];
const MOST: f64 = 5e3;
/// After how long it brakes all four, s, and how hard, of a full pedal's.
const SLOWS: (f64, f64) = (1.0, 0.3);
/// How hard a caravan puts its own brakes on, of its weight.
const DRAGS: f64 = 0.2;

/// What a trailer or its car has against snaking.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Aid {
    /// Nothing.
    #[default]
    None,
    /// Friction pads on the ball.
    Pads,
    /// The same pads on a greased ball.
    Greased,
    /// A car that brakes against the swing.
    Car,
    /// A caravan that brakes itself.
    Own,
}

impl Aid {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::None => Self::Pads,
            Self::Pads => Self::Greased,
            Self::Greased => Self::Car,
            Self::Car => Self::Own,
            Self::Own => Self::None,
        }
    }

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::None => "nothing against snaking",
            Self::Pads => "friction pads on its ball",
            Self::Greased => "friction pads on a greased ball",
            Self::Car => "a car that brakes against the swing",
            Self::Own => "brakes that it puts on itself",
        }
    }

    /// What the ball resists turning by, N·m.
    pub(super) const fn grips(self) -> f64 {
        let [clean, greased] = PADS;
        match self {
            Self::Pads => clean,
            Self::Greased => greased,
            _ => 0.0,
        }
    }
}

/// What a car's controller asks of its brakes and its engine.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(in super::super) struct Asks {
    /// The yaw torque its brakes are to give it, N·m, to the left.
    pub yaw: f64,
    /// How hard to brake all its wheels besides, of a full pedal's.
    pub all: f64,
    /// Whether the engine is to let go.
    pub cut: bool,
}

/// Watches something's yaw for a swing to and fro.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(in super::super) struct Watch {
    /// Which way it last swung, how many times it has gone over to the other, and how long ago it did.
    way: f64,
    swings: u32,
    since: f64,
    /// How long it has been at work, s; nothing while it only watches.
    pub on: Option<f64>,
    /// Whether it ever was.
    pub warned: bool,
}

impl Watch {
    /// A step of `dt` s of something that turns at `yaw` rad/s and goes at `speed` m/s. Whether it is at work.
    pub fn step(&mut self, yaw: f64, speed: f64, dt: f64) -> bool {
        let (least, enough, within) = SWING;
        let [from, down_to] = SPEEDS;
        self.since += dt;
        if yaw.abs() > least && yaw * self.way <= 0.0 {
            self.swings = if self.since < within { self.swings + 1 } else { 1 };
            (self.way, self.since) = (yaw.signum(), 0.0);
        } else if self.since > within {
            (self.way, self.swings) = (0.0, 0);
        }
        self.on = match self.on {
            Some(_) if self.swings == 0 || speed < down_to => None,
            Some(t) => Some(t + dt),
            None if self.swings >= enough && speed > from => Some(0.0),
            None => None,
        };
        self.warned |= self.on.is_some();
        self.on.is_some()
    }

    /// The same for a car whose driver steers straight: what it asks.
    pub fn car(&mut self, yaw: f64, speed: f64, dt: f64) -> Asks {
        if !self.step(yaw, speed, dt) {
            return Asks::default();
        }
        let [slow, fast] = GAIN;
        let gain = slow + (fast - slow) * det::clamp((speed * 3.6 - 60.0) / 40.0, 0.0, 1.0);
        let (after, share) = SLOWS;
        let all = if self.on.is_some_and(|t| t > after) { share } else { 0.0 };
        Asks { yaw: det::clamp(-gain * yaw, -MOST, MOST), all, cut: true }
    }

    /// The same for a caravan of `weight` N on wheels of `radius` m: what its own brakes hold each of the two with, N·m.
    pub fn caravan(&mut self, yaw: f64, speed: f64, [weight, radius]: [f64; 2], dt: f64) -> f64 {
        if self.step(yaw, speed, dt) { 0.5 * DRAGS * weight * radius } else { 0.0 }
    }
}
