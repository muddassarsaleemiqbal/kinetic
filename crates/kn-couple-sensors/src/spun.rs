//! A light aeroplane's gyroscope instruments: wheels that a vacuum pump blows round, in gimbals, and what goes wrong with them (`docs/catalogue/controls.md`, `gauge_analogue`; FAA-H-8083-15B, *Instrument Flying Handbook*, chapter 5).
//!
//! A wheel that spins keeps its axis where it is, and answers a torque by moving at right angles to it, `ṅ = τ / H`: the less it spins, the faster. Everything here follows from that.
//!
//! - **[`Horizon`]:** its axis stands up. Vanes that hang in its exhaust push it slowly towards what they feel as down, so it forgets its errors in minutes, and learns others: in a long turn "down" is the cabin's floor.
//! - **[`HeadingGyro`]:** its axis lies level and nothing tells it where north is. It drifts with the earth's own turn and by its bearings' rub, and is set by the compass every quarter of an hour.
//! - **[`TurnNeedle`]:** its gimbal is held by a spring, so it shows how fast the aeroplane turns. It has a motor of its own, and lives when the pump dies.
//! - **Toppled:** past its gimbals' stops the case turns the wheel with it, and it swings away and tumbles.
//! - **Its pump gone,** a wheel runs down in minutes, and long before it stops its horizon leans over, slowly enough that nobody sees it: what their eyes follow is wrong.
//!
//! Beside them is a [`compass`], whose card floats level in what it feels as level, and so dips with the field in every turn.

use core::f64::consts::PI;

use kn_math::{DQuat, DVec3, det};
use kn_units::{Pascals, Radians, RadiansPerSecond, Seconds};

/// The suction they are made for, Pa (5 inches of mercury), and how long they take to come up on it and to run down without, s.
const SUCTION: f64 = 16_900.0;
const COMES: f64 = 60.0;
const RUNS: f64 = 300.0;
/// A minute of arc a minute, for the rates below, rad/s.
const DEGREE_A_MINUTE: f64 = PI / 180.0 / 60.0;
/// How fast the vanes bring the horizon's axis up, and how far off they have opened, rad.
const ERECTS: f64 = 6.0 * DEGREE_A_MINUTE;
const OPENS: f64 = 1.0 * PI / 180.0;
/// What its own lack of balance turns it by, and the rub of the gimbals' bearings, at full speed (**estimates**).
const LEANS: f64 = 0.5 * DEGREE_A_MINUTE;
const RUBS: f64 = 0.10 * DEGREE_A_MINUTE;
/// The stops: how far the horizon's gimbals go in pitch and in roll, and the heading's off level, rad; and how hard they push, 1/s.
const STOPS: (f64, f64, f64) = (70.0 * PI / 180.0, 105.0 * PI / 180.0, 55.0 * PI / 180.0);
const PUSHES: f64 = 15.0;
/// The earth's turn, rad/s.
const EARTH: f64 = 7.292_1e-5;
/// The turn needle's lag, s, and the turn that its mark stands for, rad/s: 3° a second.
const LAG: f64 = 0.3;
const MARK: f64 = 3.0 * PI / 180.0;

/// What an instrument's case goes through: how it stands (ahead `x`, up `y`, to its right `z`), how it turns, and the specific force on it, all in the world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Felt {
    /// How the case stands.
    pub stands: DQuat,
    /// How it turns, rad/s.
    pub turns: DVec3,
    /// What it feels as up, m/s²: its acceleration less gravity's.
    pub force: DVec3,
}

/// A wheel on its bearings, blown round.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wheel {
    /// Its speed, a share of what it is made for, and how far it has turned, turns.
    speed: f64,
    turned: f64,
}

/// What it is made to turn at, turns a second (12,000 r/min).
const TURNS: f64 = 200.0;

impl Wheel {
    /// Its speed.
    #[must_use]
    pub const fn speed(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.speed * TURNS * 2.0 * PI)
    }

    /// How far it is round.
    #[must_use]
    pub const fn turned(&self) -> Radians {
        Radians::new(self.turned * 2.0 * PI)
    }

    /// A step on `suction`: how many times as fast as at full speed a torque moves its axis now.
    fn step(&mut self, suction: Pascals, dt: f64) -> f64 {
        // The jets push less the faster it turns; its bearings and its own wind slow it.
        let blown = (suction.value() / SUCTION).max(0.0);
        let (jets, slows) = (blown * (1.0 / COMES - 1.0 / RUNS), 1.0 / RUNS);
        let free = 1.0 / (1.0 - COMES / RUNS);
        self.speed += (jets * (free - self.speed) - slows * self.speed) * dt;
        self.turned += self.speed * TURNS * dt;
        self.turned -= self.turned.floor();
        1.0 / self.speed.max(0.02)
    }
}

/// Moves the axis `n` by `rate`, rad/s, for `dt`.
fn moved(n: DVec3, rate: DVec3, dt: f64) -> DVec3 {
    (n + (rate - n * rate.dot(n)) * dt).normalize_or(n)
}

/// An attitude indicator.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Horizon {
    /// Its wheel.
    pub wheel: Wheel,
    /// Its axis (world).
    axis: DVec3,
}

impl Default for Horizon {
    fn default() -> Self {
        Self { wheel: Wheel::default(), axis: DVec3::Y }
    }
}

impl Horizon {
    /// One at its full speed, its axis upright.
    #[must_use]
    pub const fn running() -> Self {
        Self { wheel: Wheel { speed: 1.0, turned: 0.0 }, axis: DVec3::Y }
    }

    /// Its axis (world).
    #[must_use]
    pub const fn axis(&self) -> DVec3 {
        self.axis
    }

    /// The pitch and the roll its face shows in a case that stands as `stands`: nose up and right wing down are positive.
    #[must_use]
    pub fn shows(&self, stands: DQuat) -> [Radians; 2] {
        let up = stands.inverse() * self.axis;
        // Its roll gimbal is the outer one, along the case; pitch is what is left within it.
        let roll = det::atan2(-up.z, up.y);
        let pitch = det::atan2(up.x, det::hypot(up.y, up.z));
        [Radians::new(pitch), Radians::new(roll)]
    }

    /// A step on `suction`, `north` the way north lies and `latitude` its sine.
    pub fn step(&mut self, felt: &Felt, suction: Pascals, (north, latitude): (DVec3, f64), dt: Seconds) {
        let h = dt.value();
        let quick = self.wheel.step(suction, h);
        let up = felt.force.normalize_or(DVec3::Y);
        let off = up - self.axis * up.dot(self.axis);
        // The vanes: open in full a degree off, and only as strong as what blows through them.
        let blown = (suction.value() / SUCTION).clamp(0.0, 1.2);
        let vanes = off.normalize_or_zero() * (ERECTS * blown * (off.length() / OPENS).min(1.0));
        let off_balance = felt.stands * DVec3::new(0.3, 0.0, 0.95);
        let rubs = felt.turns - self.axis * felt.turns.dot(self.axis);
        let own = off_balance * LEANS + rubs.normalize_or_zero() * (RUBS * (rubs.length() / 0.02).min(1.0));
        let rate = (vanes + own) * quick + self.stops(felt) * quick - earth(north, latitude).cross(self.axis);
        self.axis = moved(self.axis, rate, h);
    }

    /// What the gimbals' stops push its axis by.
    fn stops(&self, felt: &Felt) -> DVec3 {
        let [pitch, roll] = self.shows(felt.stands).map(Radians::value);
        let (far, wide, _) = STOPS;
        let over = |a: f64, most: f64| (a.abs() - most).max(0.0) * a.signum();
        // Pushed about the wing's axis it goes along that axis, and about the nose's along the nose.
        let (wing, nose) = (felt.stands * DVec3::Z, felt.stands * DVec3::X);
        wing * (PUSHES * over(pitch, far)) + nose * (PUSHES * over(roll, wide))
    }
}

/// The earth's turn (world): along its axis, which stands over the northern horizon by the latitude.
fn earth(north: DVec3, latitude: f64) -> DVec3 {
    let level = det::sqrt((1.0 - latitude * latitude).max(0.0));
    (north * level + DVec3::Y * latitude) * EARTH
}

/// A heading indicator.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct HeadingGyro {
    /// Its wheel.
    pub wheel: Wheel,
    /// Its axis (world), and what its card's knob has been turned by, rad.
    axis: DVec3,
    knob: f64,
}

impl Default for HeadingGyro {
    fn default() -> Self {
        Self { wheel: Wheel::default(), axis: DVec3::X, knob: 0.0 }
    }
}

impl HeadingGyro {
    /// One at its full speed, its axis along the level way `axis`.
    #[must_use]
    pub const fn running(axis: DVec3) -> Self {
        Self { wheel: Wheel { speed: 1.0, turned: 0.0 }, axis, knob: 0.0 }
    }

    /// Its axis (world).
    #[must_use]
    pub const fn axis(&self) -> DVec3 {
        self.axis
    }

    /// How far its card stands from its axis in its case.
    fn card(&self, stands: DQuat) -> f64 {
        let own = stands.inverse() * self.axis;
        // Its outer gimbal turns about the case's own upright.
        det::atan2(-own.z, own.x)
    }

    /// The heading its card shows, 0 to a whole turn, clockwise.
    #[must_use]
    pub fn shows(&self, stands: DQuat) -> Radians {
        Radians::new((self.card(stands) + self.knob).rem_euclid(2.0 * PI))
    }

    /// Pushes its knob in, which holds its gimbals and stands its axis level, and turns its card to `heading`.
    pub fn set(&mut self, stands: DQuat, heading: Radians) {
        let level = DVec3::new(self.axis.x, 0.0, self.axis.z);
        self.axis = level.normalize_or(DVec3::X);
        self.knob = heading.value() - self.card(stands);
    }

    /// A step on `suction`, `north` the way north lies and `latitude` its sine.
    pub fn step(&mut self, felt: &Felt, suction: Pascals, (north, latitude): (DVec3, f64), dt: Seconds) {
        let h = dt.value();
        let quick = self.wheel.step(suction, h);
        let deck = felt.stands * DVec3::Y;
        // Its jets keep the axis on the case's deck; the card's own bearings rub it about.
        let blown = (suction.value() / SUCTION).clamp(0.0, 1.2);
        let off = self.axis.dot(deck);
        let level = deck * (-off.signum() * ERECTS * blown * (off.abs() / OPENS).min(1.0));
        let round = deck.cross(self.axis).normalize_or_zero();
        let mut rate = (level - round * RUBS) * quick;
        // Past the stop the case leans on it, and it runs off round its card.
        let leans = det::asin(off.clamp(-1.0, 1.0));
        rate += round * (PUSHES * (leans.abs() - STOPS.2).max(0.0) * leans.signum() * quick);
        self.axis = moved(self.axis, rate - earth(north, latitude).cross(self.axis), h);
    }
}

/// A turn-and-slip indicator.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TurnNeedle {
    needle: f64,
    ball: f64,
}

impl TurnNeedle {
    /// Its needle, 1 at the mark for a turn of 3° a second to the right.
    #[must_use]
    pub const fn needle(&self) -> f64 {
        self.needle
    }

    /// Its ball: how far off its case's upright what it feels as down lies, to the right.
    #[must_use]
    pub const fn ball(&self) -> Radians {
        Radians::new(self.ball)
    }

    /// A step, its motor on if `powered`.
    pub fn step(&mut self, felt: &Felt, powered: bool, dt: Seconds) {
        let back = felt.stands.inverse();
        let (turns, force) = (back * felt.turns, back * felt.force);
        let goal = if powered { (-turns.y / MARK).clamp(-2.0, 2.0) } else { 0.0 };
        let follows = (dt.value() / LAG).min(1.0);
        self.needle += (goal - self.needle) * follows;
        let hangs = det::atan2(-force.z, force.y.max(1e-3)).clamp(-0.2, 0.2);
        self.ball += (hangs - self.ball) * follows;
    }
}

/// The heading a floating compass card settles to in a case that stands as `stands`, in the field `field` (world): its magnets lie along what of the field is level to it, and level is square to what it feels as up.
#[must_use]
pub fn compass(felt: &Felt, field: DVec3) -> Radians {
    let up = felt.force.normalize_or(DVec3::Y);
    let along = (field - up * field.dot(up)).normalize_or(DVec3::X);
    let nose = felt.stands * DVec3::X;
    let ahead = (nose - up * nose.dot(up)).normalize_or(DVec3::X);
    let turned = det::atan2(-along.cross(ahead).dot(up), along.dot(ahead));
    Radians::new(turned.rem_euclid(2.0 * PI))
}

#[cfg(test)]
mod tests;
