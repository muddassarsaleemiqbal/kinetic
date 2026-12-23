//! The hauler's driver: its place along its road, its fold by pure pursuit through the steering cylinders, one torque to
//! all six wheels, and its stops.

use kn_math::DVec3;
use kn_physics::{Drive, ExternalKind, RowSide, World};
use kn_terrain_world::GRAVITY;
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters};

use super::build::{AHEAD, BEHIND, FOLD, Hauler, MASS};
use crate::machines::hydrostat::turning;

/// Its speed on the haul road, m/s: 18 km/h, laden on an unsealed quarry road.
pub(crate) const SPEED: f64 = 5.0;
/// How long the cranes take to let it down, s, already rolling.
const LOWER: f64 = 2.0;
/// How far ahead of its front axle it aims, m: one and a half of its wheelbase, 1.5 s at its speed.
const LOOK: f64 = 7.5;
/// How fast the fold takes up its miss, 1/s, its fastest, rad/s (stop to stop in 3.4 s), and the two cylinders' moment,
/// N·m: 100 mm bores at 210 bar on 0.45 m arms.
const FOLDS: f64 = 4.0;
const SLEW: f64 = 0.46;
const CYLINDERS: f64 = 1.48e5;
/// How fast its engine takes up a miss in its speed, 1/s, and the most it pulls or holds back with, of its weight: a
/// 25 t hauler's greatest rimpull is about 200 kN.
const PULL: f64 = 1.0;
const RIMPULL: f64 = 0.45;
/// How fast its driver's foot takes up what the road goes on asking, 1/s²: a miss of 1 m/s is made up in two seconds.
const FOOT: f64 = 0.25;
/// Each wheel's drive line's fall with its rate, N·m·s/rad: the converter's slip and the hub reductions' oil.
const SLIP: f64 = 1.5e3;

/// How hard it is braked for a stop, m/s², how long it stands there, s, and the speed it is parked from, m/s.
const EASE: f64 = 1.2;
const STAY: f64 = 6.0;
const STOPPED: f64 = 0.05;
/// How long the driver's foot stays on the pedal once the hand brake is on, s.
const HOLD: f64 = 1.0;
/// The tank pressure under which its driver, warned, lifts off the engine and stops, bar: 49 CFR §571.121
/// S5.1.5 has the warning on below 60 psi.
const WARNED: f64 = 4.14;

/// What its driver is about.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) enum Halt {
    /// Driving on.
    Rolling,
    /// Braking to its stop.
    Stopping,
    /// Parked until this time, s.
    Standing(f64),
    /// Its brakes let off, waiting for the springs to be held back.
    Leaving,
}

impl Hauler {
    /// Follows its stops: how far down the pedal is, whether the hand brake is on, and whether the engine drives.
    /// `v` is its speed, m/s.
    fn follow(&mut self, v: f64) -> (f64, bool, bool) {
        let Some(air) = &self.air else { return (0.0, false, true) };
        let warned = air.tanks().into_iter().skip(1).any(|bar| bar < WARNED);
        let left = self.stop.map_or(f64::INFINITY, |stop| stop - self.s);
        let ease = |left: f64| v * v / (2.0 * left.max(0.1));
        match self.halt {
            Halt::Rolling if warned || ease(left) >= EASE => self.halt = Halt::Stopping,
            Halt::Stopping if v < STOPPED => self.halt = Halt::Standing(self.time + STAY),
            Halt::Standing(until) if self.time >= until && !warned => {
                self.stop = self.stop.map(|s| s + self.lane.length());
                self.halt = Halt::Leaving;
            }
            Halt::Leaving if air.torque() == 0.0 => (self.halt, self.throttle) = (Halt::Rolling, 0.0),
            _ => {}
        }
        let radius = self.wheels.first().map_or(1.0, |w| w.radius);
        let pedal = match self.halt {
            Halt::Stopping => air.pedal_for(MASS * if warned { EASE } else { ease(left) } * radius),
            Halt::Standing(until) if self.time < until - STAY + HOLD => air.pedal_for(MASS * EASE * radius),
            _ => 0.0,
        };
        (pedal, matches!(self.halt, Halt::Standing(_)), self.halt == Halt::Rolling)
    }

    /// Moves its place on its road on, lets the cranes go over its first [`LOWER`] seconds, folds it toward the road
    /// ahead and drives its wheels. False where its body is gone or the world refused a row.
    pub(super) fn drive(&mut self, world: &mut World) -> bool {
        let Some((pose, (v, _))) = world.pose(self.front).zip(world.velocity(self.front)) else { return false };
        let h = world.settings().step.value();
        self.time += h;
        let let_go = 0.5 - 0.5 * libm::cos(core::f64::consts::PI * (self.time / LOWER).min(1.0));
        let mut ok = true;
        for (body, (row, weight)) in [self.front, self.rear].into_iter().zip(self.cranes) {
            let Some(point) = world.pose(body).map(|p| p.position) else { return false };
            let lift = [RowSide::Body { body, force: DVec3::Y, point, moment: DVec3::ZERO }];
            let kind = ExternalKind::Bounded { cap: weight * (1.0 - let_go), slope: 0.0, rate: 0.0 };
            ok &= world.set_external_row_sides(row, &lift) && world.set_external_row(row, kind);
        }
        let ahead = pose.rotation * DVec3::X;
        // Its place on the road is where it is, taken on along the road's own direction.
        let axle = pose.transform_point(DVec3::X * (AHEAD - 1.6));
        self.s += v.dot(ahead) * h;
        let (x, z, heading, _) = self.lane.at(self.s);
        self.s += (axle.x - x) * libm::cos(heading) - (axle.z - z) * libm::sin(heading);
        let fold = self.aims((axle, ahead));
        if let Some(plant) = &mut self.plant {
            let radius = self.wheels.first().map_or(1.0, |w| w.radius);
            let now = -turning(world, self.fold.0).0;
            return ok & plant.before(world, (fold, now), v.dot(ahead), (&mut self.tyres, radius), h);
        }
        ok &= self.steer(world, fold);
        let most = RIMPULL * MASS * GRAVITY;
        let slow = SPEED - v.dot(ahead);
        let wants = MASS * PULL * slow + self.throttle;
        let (pedal, parked, drives) = self.follow(v.dot(ahead));
        if let Some(air) = &mut self.air {
            ok &= air.step((pedal, parked), &mut self.tyres, h);
        }
        // The foot moves on toward what the road asks while the engine has it to give.
        if drives && wants.abs() < most {
            self.throttle += MASS * FOOT * slow * h;
        }
        let force = if drives { wants.clamp(-most, most) } else { 0.0 };
        for w in &self.wheels {
            let rolls = -v.dot(ahead) / w.radius;
            let torque = NewtonMeters::new(SLIP * rolls - force * w.radius / 6.0);
            world.set_joint_drive(w.hub, Drive::Torque { torque, damping: NewtonMeterSecondsPerRadian::new(SLIP) });
        }
        ok
    }

    /// The fold that takes it toward its road [`LOOK`] ahead of its front axle at `axle`, which faces `ahead`: pure pursuit (Coulter,
    /// "Implementation of the pure pursuit path tracking algorithm", CMU-RI-TR-92-01, 1992), the arc through the point
    /// of curvature `κ = 2 sin α / d`, `α` the point's bearing; and the fold that holds that arc, `κ = sin γ / (l₁ cos γ + l₂)`
    /// for axles `l₁` ahead of the joint and `l₂` behind it (Corke and Ridley, "Steering kinematics for a
    /// center-articulated mobile robot", *IEEE Trans. Robotics and Automation* 17(2), 2001).
    fn aims(&self, (axle, ahead): (DVec3, DVec3)) -> f64 {
        let (x, z, _, _) = self.lane.at(self.s + LOOK);
        let to = DVec3::new(x - axle.x, 0.0, z - axle.z);
        let d2 = to.length_squared().max(1.0);
        // Left is against z for a machine facing along x.
        let curve = 2.0 * ahead.cross(to).y / d2;
        let mut fold = 0.0;
        for _ in 0..4 {
            fold = libm::asin((curve * (AHEAD * libm::cos(fold) + BEHIND)).clamp(-0.7, 0.7));
        }
        fold
    }

    /// Folds it toward `fold` by a moment at its joint, as its cylinders would.
    fn steer(&self, world: &mut World, fold: f64) -> bool {
        let rate = ((fold.clamp(-FOLD, FOLD) - self.fold(world)) * FOLDS).clamp(-SLEW, SLEW);
        let side = [RowSide::Joint { joint: self.fold.0, j: DVec3::X }];
        world.set_external_row_sides(self.fold.1, &side)
            && world.set_external_row(self.fold.1, ExternalKind::Bounded { cap: CYLINDERS, slope: 0.0, rate: -rate })
    }
}
