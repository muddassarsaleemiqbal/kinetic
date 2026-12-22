//! The hauler's driver: its place along its road, its fold by pure pursuit through the steering cylinders, and one
//! torque to all six wheels.

use kn_math::DVec3;
use kn_physics::{Drive, ExternalKind, RowSide, World};
use kn_terrain_world::GRAVITY;
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters};

use super::build::{AHEAD, BEHIND, FOLD, Hauler, MASS};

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

impl Hauler {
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
        ok &= self.steer(world, (axle, ahead));
        let most = RIMPULL * MASS * GRAVITY;
        let slow = SPEED - v.dot(ahead);
        let wants = MASS * PULL * slow + self.throttle;
        // His foot moves on toward what the road asks while the engine has it to give.
        if wants.abs() < most {
            self.throttle += MASS * FOOT * slow * h;
        }
        let force = wants.clamp(-most, most);
        for w in &self.wheels {
            let rolls = -v.dot(ahead) / w.radius;
            let torque = NewtonMeters::new(SLIP * rolls - force * w.radius / 6.0);
            world.set_joint_drive(w.hub, Drive::Torque { torque, damping: NewtonMeterSecondsPerRadian::new(SLIP) });
        }
        ok
    }

    /// Folds it toward its road [`LOOK`] ahead of its front axle at `axle`, which faces `ahead`: pure pursuit (Coulter,
    /// "Implementation of the pure pursuit path tracking algorithm", CMU-RI-TR-92-01, 1992), the arc through the point
    /// of curvature `κ = 2 sin α / d`, `α` the point's bearing; and the fold that holds that arc, `κ = sin γ / (l₁ cos γ + l₂)`
    /// for axles `l₁` ahead of the joint and `l₂` behind it (Corke and Ridley, "Steering kinematics for a
    /// center-articulated mobile robot", *IEEE Trans. Robotics and Automation* 17(2), 2001).
    fn steer(&self, world: &mut World, (axle, ahead): (DVec3, DVec3)) -> bool {
        let (x, z, _, _) = self.lane.at(self.s + LOOK);
        let to = DVec3::new(x - axle.x, 0.0, z - axle.z);
        let d2 = to.length_squared().max(1.0);
        // Left is against z for a machine facing along x.
        let curve = 2.0 * ahead.cross(to).y / d2;
        let mut fold = 0.0;
        for _ in 0..4 {
            fold = libm::asin((curve * (AHEAD * libm::cos(fold) + BEHIND)).clamp(-0.7, 0.7));
        }
        let rate = ((fold.clamp(-FOLD, FOLD) - self.fold(world)) * FOLDS).clamp(-SLEW, SLEW);
        let side = [RowSide::Joint { joint: self.fold.0, j: DVec3::X }];
        world.set_external_row_sides(self.fold.1, &side)
            && world.set_external_row(self.fold.1, ExternalKind::Bounded { cap: CYLINDERS, slope: 0.0, rate: -rate })
    }
}
