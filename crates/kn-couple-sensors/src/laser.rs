//! A rotating laser on its tripod, and the receiver that finds its plane (`docs/design/computers-hardware.md` §4.1).
//!
//! The head levels itself on a servo within some 5° of upright and sweeps a beam round, level or at the slope it is set to: a plane over a whole site, right to
//! 10 arc-seconds, which is 1.5 mm at 30 m. A receiver on a mast has a strip of photodiodes that says how far from its middle the beam crosses it.
//!
//! - **Knocked**, the head levels itself again but at another height, and everything that follows it would be wrong by as much. So it measures its own height against where it
//!   settled, and more than some millimetres off it shuts its beam until somebody looks ([`Beam::Knocked`]).
//! - **Hidden**, by a machine, a wall or a person, the receiver has nothing, and so it has through dust, rain and fog past where the light that gets there is what clear air leaves at the end of its reach.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, World};
use kn_units::{Meters, Seconds};

use crate::error::{Channel, Grade};
use crate::inertial::Mount;

/// How far from upright its servo reaches, rad, and how fast it takes what is left out, 1/s.
const LEVELS: f64 = 5.0 * core::f64::consts::PI / 180.0;
const SERVO: f64 = 1.0;
/// What is left of its tilt when it counts as level, rad: 30 arc-seconds.
const LEVEL: f64 = 1.5e-4;
/// Its own error on each axis, rad: 10 arc-seconds at the most, as makers give it, taken as two spreads.
const TRUE: f64 = 2.4e-5;
/// How long its height is watched from once it has levelled, s, and how far it may move, m.
const ALERTS: (f64, f64) = (1.0, 0.004);

/// What its beam does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Beam {
    /// Its servo is still levelling it.
    #[default]
    Levelling,
    /// It sweeps its plane.
    Sweeping,
    /// Its tripod leans farther than the servo reaches.
    Leaning,
    /// It has moved since it was set up.
    Knocked,
}

/// A rotating laser.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Laser {
    /// Where its head is, its own axes ahead (x), up (y) and to its right.
    pub mount: Mount,
    /// The slopes it is set to, ahead and to its right: the tangents.
    pub slope: [f64; 2],
    /// How far a receiver finds it in clear air.
    pub reach: Meters,
    /// Whether it shuts its beam when it has been knocked.
    pub watched: bool,
    own: [Channel; 2],
    /// The tilt its servo has not taken out, on its two axes, rad, and the head's as it was last seen.
    left: [f64; 2],
    seen: Option<[f64; 2]>,
    level: f64,
    height: Option<f64>,
    beam: Beam,
}

impl Laser {
    /// One switched on where it stands, level, its errors from `seed`.
    #[must_use]
    pub fn new(mount: Mount, seed: u64) -> Self {
        let grade = Grade { bias: TRUE, range: f64::INFINITY, ..Grade::default() };
        Self {
            mount,
            slope: [0.0; 2],
            reach: Meters::new(300.0),
            watched: true,
            own: [0, 1].map(|k| Channel::new(grade, seed, k)),
            left: [0.0; 2],
            seen: None,
            level: 0.0,
            height: None,
            beam: Beam::Levelling,
        }
    }

    /// What its beam does.
    #[must_use]
    pub const fn beam(&self) -> Beam {
        self.beam
    }

    /// Sets it up anew where it stands.
    pub const fn set_up(&mut self) {
        (self.height, self.level, self.beam) = (None, 0.0, Beam::Levelling);
    }

    /// Follows a step of the world.
    pub fn step(&mut self, world: &World, dt: Seconds) {
        let Some((pose, ..)) = self.mount.motion(world) else { return };
        let up = pose.rotation * DVec3::Y;
        let (ahead, right) = axes(pose.rotation * DVec3::X);
        let leans = [up.dot(ahead), up.dot(right)];
        let before = self.seen.unwrap_or([0.0; 2]);
        self.seen = Some(leans);
        let takes = det::exp(-SERVO * dt.value());
        for ((left, now), was) in self.left.iter_mut().zip(leans).zip(before) {
            *left = (*left + now - was) * takes;
        }
        let off = det::hypot(self.left[0], self.left[1]);
        self.level = if off < LEVEL { self.level + dt.value() } else { 0.0 };
        let (settles, moves) = ALERTS;
        if self.level > settles && self.height.is_none() {
            self.height = Some(pose.position.y);
        }
        let moved = self.height.is_some_and(|h| (pose.position.y - h).abs() > moves);
        self.beam = if up.y < det::cos(LEVELS) {
            Beam::Leaning
        } else if self.watched && (moved || self.beam == Beam::Knocked) {
            Beam::Knocked
        } else if off < LEVEL {
            Beam::Sweeping
        } else {
            Beam::Levelling
        };
    }

    /// The plane it sweeps, a point of it and its normal; none while its beam is shut.
    #[must_use]
    pub fn plane(&self, world: &World) -> Option<(DVec3, DVec3)> {
        if self.beam != Beam::Sweeping {
            return None;
        }
        let (pose, ..) = self.mount.motion(world)?;
        let (ahead, right) = axes(pose.rotation * DVec3::X);
        let [a, b] = [0, 1].map(|k| {
            let get = |of: &[f64; 2]| of.get(k).copied().unwrap_or(0.0);
            get(&self.slope) - get(&self.left) + self.own.get(k).map_or(0.0, Channel::bias)
        });
        Some((pose.position, (DVec3::Y - ahead * a - right * b).normalize()))
    }
}

/// The level directions ahead, as near `x` as there is, and to the right of that.
fn axes(x: DVec3) -> (DVec3, DVec3) {
    let ahead = DVec3::new(x.x, 0.0, x.z).normalize_or(DVec3::X);
    (ahead, ahead.cross(DVec3::Y))
}

/// A receiver on a mast.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Finder {
    /// Where its strip's middle is, the strip along its y.
    pub mount: Mount,
    /// How long the strip is.
    pub window: Meters,
    /// How long it goes on giving its last reading when the beam does not come round, s.
    pub keeps: f64,
    /// The time since it was last swept, and where, m over its middle.
    since: f64,
    read: Option<f64>,
}

impl Finder {
    /// One of a machine's: a strip of 0.2 m that gives up after three turns of a head that goes round ten times a second.
    #[must_use]
    pub const fn new(mount: Mount) -> Self {
        Self { mount, window: Meters::new(0.2), keeps: 0.3, since: 0.0, read: None }
    }

    /// Where the beam crossed it last, m over its middle: over it, the machine is low. None once it has lost it.
    #[must_use]
    pub const fn read(&self) -> Option<f64> {
        self.read
    }

    /// Where `laser`'s plane crosses the line of its strip, m over its middle, however far off the strip: what a hand slides it along its mast by.
    #[must_use]
    pub fn off(&self, world: &World, laser: &Laser) -> Option<f64> {
        let (point, normal) = laser.plane(world)?;
        let (pose, ..) = self.mount.motion(world)?;
        let along = (pose.rotation * DVec3::Y).dot(normal);
        (along > 0.5).then(|| (point - pose.position).dot(normal) / along)
    }

    /// Follows a step. `clear` gives the share of the light that the air between two points lets by; the bodies `own` do not hide it, and ground that does is the caller's to add to `clear`.
    pub fn step(&mut self, world: &World, laser: &Laser, own: &[BodyId], clear: impl FnOnce(DVec3, DVec3) -> f64) {
        self.since += world.settings().step.value();
        let half = 0.5 * self.window.value();
        let swept = self.off(world, laser).filter(|off| off.abs() <= half).filter(|_| {
            let ends = laser.mount.motion(world).zip(self.mount.motion(world));
            ends.is_some_and(|((from, ..), (to, ..))| {
                let (from, to) = (from.position, to.position);
                let mut except = own.to_vec();
                except.push(self.mount.body);
                // The light on the strip falls with the distance, as the beam spends less of its turn on it.
                clear(from, to) * laser.reach.value() >= (to - from).length()
                    && world.first_between(laser.mount.body, (from, to), Meters::new(0.004), &except).is_none()
            })
        });
        if swept.is_some() {
            (self.read, self.since) = (swept, 0.0);
        } else if self.since > self.keeps {
            self.read = None;
        }
    }
}
