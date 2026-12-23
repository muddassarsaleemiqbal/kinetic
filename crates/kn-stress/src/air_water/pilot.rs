//! AW5's autopilot: just enough to keep each aircraft on its sortie while it is timed. Pitch attitude on the climb
//! rate (with an integral for the trim), throttle on the airspeed, bank on the course, ailerons on the bank, and a
//! yaw damper on the rudder that also takes out the sideslip. Its gains and signs were found by flying it
//! (2026-12-18); with the body axes x ahead, y up and z to starboard, every surface is positive trailing edge down
//! (the rudder's to starboard).

use kn_math::{DVec3, det};
use kn_physics::Pose;

/// The gravity the bank's feed-forward uses, m/s².
const G: f64 = 9.806_65;
/// The glide slope of a landing, rad (3°).
const GLIDE: f64 = 0.052_4;
/// The fuselage's centre over the ground with its wheels just on it, m, the height of the wheels a landing starts its flare at, m, and how
/// the flare's sink falls with that height: this much of it a second, and this much at the last, m/s.
pub const STANDS: f64 = 1.45;
const FLARE: (f64, f64, f64) = (9.0, 0.3, 0.4);
/// The fuselage's centre over the water with its floats' keels just on it, m; how near that it is still flown as on the water, m; and the
/// attitude its elevator asks for there, rad, of which it gets less than half: up on its step to take off, and held off as it comes down, or its bows dig in.
pub const AFLOAT: f64 = 2.45;
const SKIMS: f64 = 0.15;
const STEPS: (f64, f64) = (0.25, 0.3);
/// How hard its nose follows the climb rate, rad per m/s, and how fast its trim does, rad/s per m/s: flying, and in the flare.
const FOLLOWS: [(f64, f64); 2] = [(0.02, 0.01), (0.06, 0.05)];
/// The nose's attitude held rolling, rad, the share of the wheels' load braked with, and the brakes' speed, m/s, below which only half is.
const ROLLS: (f64, f64) = (0.02, 0.3);
/// How fast it dives for each metre a second it is slower than it should be.
const DIVES: f64 = 3.0;
/// The nose's attitude that flies level at cruise, rad.
const LEVEL: f64 = 0.02;
/// The distance a course or circle is closed over, m.
const CLOSE: f64 = 250.0;

/// What an aircraft is out to do.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Sortie {
    /// A right-hand circle about `centre` (x, z) of `radius` at height `height`.
    Circuit { centre: DVec3, radius: f64, height: f64 },
    /// Straight and level along `course`, leaving a wake.
    Lead { course: Course, height: f64 },
    /// Straight and level along `course` through a leader's wake.
    Trail { course: Course, height: f64 },
    /// A 3° approach along `course` from `start` m above the ground, flaps down, a flare, and a stop on the brakes.
    Landing { course: Course, start: f64 },
    /// On floats: off the water along `course` and up to `height`, or down onto it again.
    Floats { course: Course, height: f64, away: bool },
    /// Along the ridge's windward slope at `height`, in its lift.
    Ridge { course: Course, height: f64 },
    /// Straight and level along `course` in the icing cloud.
    Icing { course: Course, height: f64 },
    /// Straight along `course` at airspeed `speed`, diving for what its engine cannot give.
    Dive { course: Course, speed: f64 },
    /// In cloud at `height`, its wings kept level by its instruments.
    Blind { height: f64 },
    /// Up through cloud with its throttle open, its nose set `by` what it goes by.
    Climb { by: Climbs },
}

/// What a climb's nose is set by.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Climbs {
    /// The attitude it is known to climb at.
    Nose,
    /// The airspeed its needle shows and the one to hold, m/s.
    Speed([f64; 2]),
}

/// A straight course over the ground: a point on it and its direction (unit, level).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Course {
    /// A point on it.
    pub at: DVec3,
    /// Its direction.
    pub along: DVec3,
}

impl Course {
    /// The course's bearing, rad from +x toward +z.
    fn bearing(self) -> f64 {
        det::atan2(self.along.z, self.along.x)
    }

    /// The bearing that brings `position` back onto the course, and how far it has come along it.
    fn steer(self, position: DVec3) -> (f64, f64) {
        let off = position - self.at;
        let starboard = DVec3::new(-self.along.z, 0.0, self.along.x);
        (self.bearing() - det::atan(off.dot(starboard) / CLOSE), off.dot(self.along))
    }
}

/// The settings the autopilot asks for: the five surfaces (port aileron, starboard aileron, flaps, elevator,
/// rudder), rad, and the throttle, 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Commands {
    /// The surfaces' deflections.
    pub surfaces: [f64; 5],
    /// The throttle.
    pub throttle: f64,
    /// The share of their load the main wheels are braked with, and the nosewheel's angle to port, rad.
    pub ground: (f64, f64),
}

/// What a pilot in cloud takes the aeroplane's nose, bank and heading to be, rad: nose up, right wing down and to the right are positive.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sight {
    /// The nose over the horizon.
    pub pitch: f64,
    /// The bank.
    pub bank: f64,
    /// How far the heading is off to the left of the one to fly, if it is looked at.
    pub astray: f64,
    /// Whether the height is looked at too, or the nose only kept where the instrument shows it level.
    pub height: bool,
}

/// The nose a climb is known to be flown at, rad, and what the needle's error moves it by, rad/m and rad·s/m.
const CLIMBS: (f64, f64, f64) = (0.09, 1.5e-3, 8.0e-3);

/// The autopilot of one aircraft.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pilot {
    /// Its sortie.
    pub sortie: Sortie,
    /// What it sees by, in cloud; else it knows how it flies.
    pub sight: Option<Sight>,
    /// The pitch attitude it trims to, rad.
    trim: f64,
    /// The throttle it trims to.
    power: f64,
}

/// What the autopilot reads: the airframe's pose, its velocity and spin (world axes), the wind at it and the ground's
/// height under it.
#[derive(Clone, Copy, Debug)]
pub struct Reading {
    /// The pose.
    pub pose: Pose,
    /// The velocity.
    pub velocity: DVec3,
    /// The spin.
    pub spin: DVec3,
    /// The wind.
    pub wind: DVec3,
    /// The ground's height under it, m.
    pub ground: f64,
    /// Whether its main wheels are on the ground.
    pub down: bool,
}

impl Pilot {
    /// A pilot flying `sortie`, trimmed for cruise.
    #[must_use]
    pub const fn new(sortie: Sortie) -> Self {
        Self { sortie, sight: None, trim: 0.03, power: 0.6 }
    }

    /// The airspeed its sortie flies at, m/s.
    #[must_use]
    pub const fn speed(&self) -> f64 {
        match self.sortie {
            Sortie::Landing { .. } | Sortie::Floats { .. } => 34.0,
            Sortie::Ridge { .. } => 45.0,
            Sortie::Icing { .. } => 50.0,
            Sortie::Climb { .. } => 45.0,
            Sortie::Dive { speed, .. } => speed,
            _ => 55.0,
        }
    }

    /// Its flaps, rad.
    #[must_use]
    pub const fn flaps(&self) -> f64 {
        match self.sortie {
            Sortie::Landing { .. } => 0.35,
            Sortie::Floats { .. } => 0.2,
            _ => 0.0,
        }
    }

    /// The climb rate it wants and the bank and course it steers by, from where it is.
    fn wants(&self, position: DVec3, speed: f64, ground: f64) -> (f64, f64, f64) {
        let hold = |height: f64| det::clamp(0.25 * (height - position.y), -4.0, 4.0);
        match self.sortie {
            Sortie::Circuit { centre, radius, height } => {
                let out = DVec3::new(position.x - centre.x, 0.0, position.z - centre.z);
                let around = det::atan2(out.z, out.x) + core::f64::consts::FRAC_PI_2;
                let course = around + det::atan((out.length() - radius) / CLOSE);
                (hold(height), det::atan(speed * speed / (G * radius)), course)
            }
            Sortie::Lead { course, height }
            | Sortie::Trail { course, height }
            | Sortie::Ridge { course, height }
            | Sortie::Icing { course, height } => (hold(height), 0.0, course.steer(position).0),
            Sortie::Dive { course, speed: to } => {
                // As steep as its own weight must make up, over what it flies level.
                (det::clamp(-DIVES * (to - speed), -45.0, 2.0), 0.0, course.steer(position).0)
            }
            Sortie::Blind { height } => (hold(height), 0.0, 0.0),
            Sortie::Climb { .. } => (0.0, 0.0, 0.0),
            Sortie::Floats { course, height, away } => {
                let floats = position.y - ground - AFLOAT;
                let sinks = -det::min(FLARE.1 * det::max(floats, 0.0) + 0.5 * FLARE.2, speed * GLIDE);
                (if away { hold(height) } else { sinks }, 0.0, course.steer(position).0)
            }
            Sortie::Landing { course, start } => {
                let (bearing, gone) = course.steer(position);
                let wheels = position.y - ground - STANDS;
                if wheels < FLARE.0 {
                    // The glide's own sink until the flare's is less.
                    return (-det::min(FLARE.1 * det::max(wheels, 0.0) + FLARE.2, speed * GLIDE), 0.0, bearing);
                }
                let above = start - GLIDE * gone;
                (det::clamp(-speed * GLIDE + 0.3 * (above + ground - position.y), -5.0, 3.0), 0.0, bearing)
            }
        }
    }

    /// How high its wheels, or its floats, are as it comes down to land, m, its centre `height` over the ground; else none.
    const fn feet(&self, height: f64) -> Option<f64> {
        match self.sortie {
            Sortie::Landing { .. } => Some(height - STANDS),
            Sortie::Floats { away: false, .. } => Some(height - AFLOAT),
            _ => None,
        }
    }

    /// On the water: its wings level, along its course, its throttle open to go `away` and shut otherwise, up on its step.
    fn skim(
        &self,
        away: bool,
        (forward, starboard): (DVec3, DVec3),
        (spin, course): (DVec3, f64),
        speed: f64,
    ) -> Commands {
        let (pitch, bank) =
            (det::asin(det::clamp(forward.y, -1.0, 1.0)), det::asin(det::clamp(-starboard.y, -1.0, 1.0)));
        let wanted = if away { STEPS.0 } else { STEPS.1 };
        let elevator = det::clamp(-1.2 * (wanted - pitch) + 0.4 * spin.z, -0.35, 0.35);
        let aileron = det::clamp(bank + 0.25 * spin.x, -0.3, 0.3);
        let head = det::atan2(forward.z, forward.x);
        let astray = det::atan2(det::sin(course - head), det::cos(course - head));
        let rudder = det::clamp(astray + 0.3 * spin.y, -0.4, 0.4);
        // Shut once it is down and slow; a little of it to stay on the step until then.
        let throttle = if away {
            1.0
        } else if speed > 20.0 {
            0.1
        } else {
            0.0
        };
        Commands { surfaces: [-aileron, aileron, self.flaps(), elevator, rudder], throttle, ground: (0.0, 0.0) }
    }

    /// The settings for the coming step of `dt` seconds.
    pub fn command(&mut self, now: &Reading, dt: f64) -> Commands {
        let back = now.pose.rotation.inverse();
        let (forward, starboard) = (now.pose.rotation * DVec3::X, now.pose.rotation * DVec3::Z);
        let air = back * (now.wind - now.velocity);
        let speed = det::max(air.length(), 1.0);
        let spin = back * now.spin;
        let (climb, feed, course) = self.wants(now.pose.position, speed, now.ground);
        if let Sortie::Floats { away, .. } = self.sortie
            && now.pose.position.y - now.ground < AFLOAT + SKIMS
        {
            return self.skim(away, (forward, starboard), (spin, course), now.velocity.length());
        }
        // Longitudinal: pitch on the climb rate, throttle on the airspeed.
        let climb_error = climb - now.velocity.y;
        let flares = self.feet(now.pose.position.y - now.ground).filter(|h| *h < FLARE.0);
        let [flying, flaring] = FOLLOWS;
        let (follows, trims) = if flares.is_some() { flaring } else { flying };
        if !matches!(self.sortie, Sortie::Climb { .. }) {
            self.trim = det::clamp(self.trim + trims * climb_error * dt, -0.15, 0.3);
        }
        let pitch = self.sight.map_or_else(|| det::asin(det::clamp(forward.y, -1.0, 1.0)), |s| s.pitch);
        let wanted = if self.sight.is_some_and(|s| !s.height) {
            LEVEL
        } else {
            det::clamp(self.trim + follows * climb_error, -0.25, 0.35)
        };
        let wanted = match self.sortie {
            Sortie::Climb { by: Climbs::Nose } => CLIMBS.0,
            Sortie::Climb { by: Climbs::Speed([shown, held]) } => {
                // Too fast, and the nose comes up.
                self.trim = det::clamp(self.trim + CLIMBS.1 * (shown - held) * dt, -0.2, 0.5);
                det::clamp(self.trim + CLIMBS.2 * (shown - held), -0.25, 0.6)
            }
            _ => wanted,
        };
        let elevator = det::clamp(-1.2 * (wanted - pitch) + 0.4 * spin.z, -0.35, 0.35);
        let speed_error = self.speed() - speed;
        self.power = det::clamp(self.power + 0.02 * speed_error * dt, 0.0, 1.0);
        // Eased shut through the flare, since the engine it shuts holds the aeroplane back.
        let shut = flares.map_or(1.0, |h| det::clamp(h / FLARE.0, 0.0, 1.0));
        let throttle = shut * det::clamp(self.power + 0.08 * speed_error, 0.0, 1.0);
        let throttle = if matches!(self.sortie, Sortie::Climb { .. }) { 1.0 } else { throttle };
        // Lateral: bank on the course over the ground, ailerons on the bank, rudder on the slip and the yaw rate.
        let track = det::atan2(now.velocity.z, now.velocity.x);
        let off = det::atan2(det::sin(course - track), det::cos(course - track));
        let off = self.sight.map_or(off, |s| s.astray);
        let bank_wanted = det::clamp(feed + 1.2 * off, -0.5, 0.5);
        let bank = self.sight.map_or_else(|| det::asin(det::clamp(-starboard.y, -1.0, 1.0)), |s| s.bank);
        let aileron = det::clamp(1.0 * (bank - bank_wanted) + 0.25 * spin.x, -0.3, 0.3);
        let rudder = det::clamp(-2.0 * air.z / speed + 0.3 * spin.y, -0.3, 0.3);
        if now.down {
            // Rolling: the nose let down, straight along the course on the nosewheel, and braked.
            let head = det::atan2(forward.z, forward.x);
            let astray = det::atan2(det::sin(course - head), det::cos(course - head));
            let elevator = det::clamp(-1.2 * (ROLLS.0 - pitch) + 0.4 * spin.z, -0.35, 0.35);
            let steer = det::clamp(-astray - 0.3 * spin.y, -0.3, 0.3);
            let surfaces = [-aileron, aileron, self.flaps(), elevator, rudder];
            return Commands { surfaces, throttle: 0.0, ground: (ROLLS.1, steer) };
        }
        Commands { surfaces: [-aileron, aileron, self.flaps(), elevator, rudder], throttle, ground: (0.0, 0.0) }
    }
}
