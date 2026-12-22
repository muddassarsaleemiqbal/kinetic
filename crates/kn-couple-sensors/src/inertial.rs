//! Accelerometers and gyroscopes, bolted where they are.
//!
//! An accelerometer feels its own mounting point's acceleration less gravity's, the specific force: away from the middle of
//! a machine that turns it feels the turn too, `ω̇ × r + ω × (ω × r)` (Titterton and Weston, *Strapdown Inertial Navigation
//! Technology*, 2nd ed., IET 2004, ch. 3). It is taken here from how the point's own velocity changed since the last
//! sample, so all of that is in it, with every shake its bracket passes on. A gyroscope feels the turn alone, wherever it is.
//! A sensor bolted on askew reads askew: its axes are its mount's.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Pose, World};

use crate::error::{Channel, Grade};

/// Where a sensor is: its body, and its own pose in that body's axes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Mount {
    /// The body it is bolted to.
    pub body: BodyId,
    /// Its middle and its axes there.
    pub pose: Pose,
}

impl Mount {
    /// On `body` at `at`, its axes the body's.
    #[must_use]
    pub const fn at(body: BodyId, at: DVec3) -> Self {
        Self { body, pose: Pose::new(at, DQuat::IDENTITY) }
    }

    /// Where it is, how it stands, and how it moves and turns (world).
    #[must_use]
    pub fn motion(&self, world: &World) -> Option<(Pose, DVec3, DVec3)> {
        let (pose, (v, spin)) = (world.pose(self.body)?, world.velocity(self.body)?);
        let own = pose.compose(&self.pose);
        // The body's own origin is what its velocity is of.
        Some((own, v + spin.cross(own.position - pose.position), spin))
    }
}

/// What an inertial unit gives.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reading {
    /// The specific force along its axes, m/s²: `g` upward at rest.
    pub force: DVec3,
    /// The rate of turn about them, rad/s.
    pub turn: DVec3,
}

/// A six-axis inertial unit.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Inertial {
    /// Where it is.
    pub mount: Mount,
    /// The time between its samples, s.
    pub every: f64,
    forces: [Channel; 3],
    turns: [Channel; 3],
    /// The time since its last sample, and its mount's velocity then.
    since: f64,
    before: Option<DVec3>,
    reading: Reading,
}

/// Milligees and degrees an hour in SI.
const MILLIGEE: f64 = 9.806_65e-3;
const DEGREE: f64 = core::f64::consts::PI / 180.0;

impl Inertial {
    /// A unit of these grades, its draws from `seed`.
    #[must_use]
    pub fn new(mount: Mount, every: f64, (force, turn): (Grade, Grade), seed: u64) -> Self {
        let three = |grade: Grade, from: u64| [0, 1, 2].map(|k| Channel::new(grade, seed, from + k));
        Self {
            mount,
            every,
            forces: three(force, 0),
            turns: three(turn, 3),
            since: 0.0,
            before: None,
            reading: Reading::default(),
        }
    }

    /// A small silicon unit as stability controls, drones and grade controls have: 100 samples a second, ±16 g and ±2000
    /// °/s in 16 bits. The figures are typical of the class's datasheets (100 µg/√Hz and 0.005 °/s/√Hz, some tens of milligees
    /// and half a degree a second off at switch-on), not one maker's.
    #[must_use]
    pub fn silicon(mount: Mount, seed: u64) -> Self {
        let force = Grade {
            bandwidth: 40.0,
            density: 0.1 * MILLIGEE,
            bias: 20.0 * MILLIGEE,
            wander: (0.05 * MILLIGEE, 300.0),
            scale: 0.005,
            range: 16_000.0 * MILLIGEE,
            step: 16_000.0 * MILLIGEE / 32_768.0,
        };
        let turn = Grade {
            bandwidth: 40.0,
            density: 0.005 * DEGREE,
            bias: 0.5 * DEGREE,
            wander: (5.0 / 3600.0 * DEGREE, 300.0),
            scale: 0.005,
            range: 2000.0 * DEGREE,
            step: 2000.0 * DEGREE / 32_768.0,
        };
        Self::new(mount, 0.01, (force, turn), seed)
    }

    /// Its last sample.
    #[must_use]
    pub const fn reading(&self) -> Reading {
        self.reading
    }

    /// Takes a sample if one is due, after a step of the world; whether it did.
    pub fn step(&mut self, world: &World) -> bool {
        let Some((pose, velocity, spin)) = self.mount.motion(world) else { return false };
        self.since += world.settings().step.value();
        let Some(before) = self.before else {
            (self.before, self.since) = (Some(velocity), 0.0);
            return false;
        };
        if self.since < self.every * (1.0 - 1e-9) {
            return false;
        }
        let dt = self.since;
        let felt = pose.rotation.conjugate() * ((velocity - before) / dt - world.settings().gravity);
        let turn = pose.rotation.conjugate() * spin;
        let read = |channels: &mut [Channel; 3], truth: DVec3| {
            let mut out = truth.to_array();
            for (value, channel) in out.iter_mut().zip(channels) {
                *value = channel.read(*value, dt);
            }
            DVec3::from_array(out)
        };
        self.reading = Reading { force: read(&mut self.forces, felt), turn: read(&mut self.turns, turn) };
        (self.before, self.since) = (Some(velocity), 0.0);
        true
    }
}
