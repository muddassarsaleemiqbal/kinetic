//! A wheel of AW4's trucks and AW5's aircraft: a spring and damper from its mount to the ground, and its tyre's brush across the
//! road (`kn_tyre::brush`, after Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., 2012, §3.2) with the drive along it,
//! both inside the friction circle of its load. The wheel has no body of its own: it rolls at the road's speed, so the
//! drive is a force at the patch and the tyre's slip is its slip angle alone.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, Pose, World};
use kn_tyre::brush::{Brush, Slip};
use kn_units::{Meters, MetersPerSecond, Newtons};

/// A wheel's spring and tyre.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Strut {
    /// The spring's rate, N/m, its damping, N·s/m, and its free length from the mount to the wheel's centre, m.
    pub spring: (f64, f64, f64),
    /// The tyre's rolling radius, m.
    pub radius: f64,
    /// The tyre's slip and cornering stiffnesses, N per unit slip, and its patch's half-length, m.
    pub tyre: (f64, f64, f64),
}

impl Strut {
    /// A light truck's: 265/70 R17 near its rated load.
    pub const TRUCK: Self = Self { spring: (64_000.0, 3_900.0, 0.4), radius: RADIUS, tyre: (80_000.0, 60_000.0, 0.1) };
    /// A light aircraft's leg: a 6.00-6 tyre on a sprung leg that sits 8 cm down under a third of 1,175 kg (estimates).
    pub const AIRCRAFT: Self =
        Self { spring: (48_000.0, 4_500.0, 0.55), radius: 0.2, tyre: (40_000.0, 25_000.0, 0.06) };
}

/// The trucks' tyres' rolling radius, m.
pub const RADIUS: f64 = 0.4;
/// Sliding friction as a share of the peak (Savkoor's ratio held fixed).
const SLIDING: f64 = 0.8;
/// The speed below which the slip is read against this speed, m/s.
const LOW: f64 = 2.0;

/// A wheel on its chassis.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wheel {
    /// Where its spring meets the chassis, in the chassis's axes.
    pub mount: DVec3,
    /// Whether it steers.
    pub steered: bool,
    /// Its spring and tyre.
    pub strut: Strut,
}

impl Wheel {
    /// Puts the wheel's spring and tyre on `chassis` at `pose` moving at `(v, w)` for the coming step, over ground
    /// at height `ground` with upward normal `normal`: `steer` rad to the left if it steers, `drive` N along it, `mu` the road's peak friction.
    /// Returns the wheel's load, N.
    pub fn press(
        &self,
        world: &mut World,
        (chassis, pose, (v, w)): (BodyId, Pose, (DVec3, DVec3)),
        (ground, normal): (f64, DVec3),
        (steer, drive, mu): (f64, f64, f64),
    ) -> f64 {
        let at = pose.position + pose.rotation * self.mount;
        let Strut { spring, radius, tyre } = self.strut;
        let squeeze = spring.2 - (at.y - ground - radius);
        if squeeze <= 0.0 {
            return 0.0;
        }
        let velocity = v + w.cross(at - pose.position);
        let load = det::max(spring.0 * squeeze - spring.1 * velocity.y, 0.0);
        let turn = if self.steered { steer } else { 0.0 };
        let ahead = pose.rotation * DVec3::new(det::cos(turn), 0.0, -det::sin(turn));
        let left = (pose.rotation * DVec3::Y).cross(ahead);
        let (along_speed, across_speed) = (velocity.dot(ahead), velocity.dot(left));
        let brush = Brush {
            slip_stiffness: Newtons::new(tyre.0),
            cornering_stiffness: Newtons::new(tyre.1),
            friction: [mu, mu],
            half_length: Meters::new(tyre.2),
        };
        let speeds = [MetersPerSecond::new(along_speed), MetersPerSecond::new(across_speed)];
        let slip = Slip::reading(speeds, speeds[0], MetersPerSecond::new(LOW));
        let across = brush.force(slip, Newtons::new(load), SLIDING).force[1].value();
        let most = mu * load;
        let along = det::clamp(drive, -most, most);
        let total = det::hypot(along, across);
        let share = if total > most && total > 0.0 { most / total } else { 1.0 };
        let patch = DVec3::new(at.x, ground, at.z);
        world.apply_force(chassis, normal * load + (ahead * along + left * across) * share, patch);
        load
    }
}
