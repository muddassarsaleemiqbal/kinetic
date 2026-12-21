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
/// The height a landing floats at in ground effect, m: its fuselage's centre, with the wing 3.6 m up.
const FLOAT: f64 = 4.0;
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
    /// A 3° approach along `course` from `start` m above the ground, flaps down, to float in ground effect.
    Landing { course: Course, start: f64 },
    /// Along the ridge's windward slope at `height`, in its lift.
    Ridge { course: Course, height: f64 },
    /// Straight and level along `course` in the icing cloud.
    Icing { course: Course, height: f64 },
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
}

/// The autopilot of one aircraft.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pilot {
    /// Its sortie.
    pub sortie: Sortie,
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
}

impl Pilot {
    /// A pilot flying `sortie`, trimmed for cruise.
    #[must_use]
    pub const fn new(sortie: Sortie) -> Self {
        Self { sortie, trim: 0.03, power: 0.6 }
    }

    /// The airspeed its sortie flies at, m/s.
    #[must_use]
    pub const fn speed(&self) -> f64 {
        match self.sortie {
            Sortie::Landing { .. } => 34.0,
            Sortie::Ridge { .. } => 45.0,
            Sortie::Icing { .. } => 50.0,
            _ => 55.0,
        }
    }

    /// Its flaps, rad.
    #[must_use]
    pub const fn flaps(&self) -> f64 {
        if matches!(self.sortie, Sortie::Landing { .. }) { 0.35 } else { 0.0 }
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
            Sortie::Landing { course, start } => {
                let (bearing, gone) = course.steer(position);
                let above = det::max(start - GLIDE * gone, FLOAT);
                let sink = if above > FLOAT { -speed * GLIDE } else { 0.0 };
                (det::clamp(sink + 0.3 * (above + ground - position.y), -5.0, 3.0), 0.0, bearing)
            }
        }
    }

    /// The settings for the coming step of `dt` seconds.
    pub fn command(&mut self, now: &Reading, dt: f64) -> Commands {
        let back = now.pose.rotation.inverse();
        let (forward, starboard) = (now.pose.rotation * DVec3::X, now.pose.rotation * DVec3::Z);
        let air = back * (now.wind - now.velocity);
        let speed = det::max(air.length(), 1.0);
        let spin = back * now.spin;
        let (climb, feed, course) = self.wants(now.pose.position, speed, now.ground);
        // Longitudinal: pitch on the climb rate, throttle on the airspeed.
        let climb_error = climb - now.velocity.y;
        self.trim = det::clamp(self.trim + 0.01 * climb_error * dt, -0.15, 0.3);
        let pitch = det::asin(det::clamp(forward.y, -1.0, 1.0));
        let wanted = det::clamp(self.trim + 0.02 * climb_error, -0.25, 0.35);
        let elevator = det::clamp(-1.2 * (wanted - pitch) + 0.4 * spin.z, -0.35, 0.35);
        let speed_error = self.speed() - speed;
        self.power = det::clamp(self.power + 0.02 * speed_error * dt, 0.0, 1.0);
        let throttle = det::clamp(self.power + 0.08 * speed_error, 0.0, 1.0);
        // Lateral: bank on the course over the ground, ailerons on the bank, rudder on the slip and the yaw rate.
        let track = det::atan2(now.velocity.z, now.velocity.x);
        let off = det::atan2(det::sin(course - track), det::cos(course - track));
        let bank_wanted = det::clamp(feed + 1.2 * off, -0.5, 0.5);
        let bank = det::asin(det::clamp(-starboard.y, -1.0, 1.0));
        let aileron = det::clamp(1.0 * (bank - bank_wanted) + 0.25 * spin.x, -0.3, 0.3);
        let rudder = det::clamp(-2.0 * air.z / speed + 0.3 * spin.y, -0.3, 0.3);
        Commands { surfaces: [-aileron, aileron, self.flaps(), elevator, rudder], throttle }
    }
}
