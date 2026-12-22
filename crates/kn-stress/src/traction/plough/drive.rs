//! A tractor's driver: its place along its path, its steering by the Stanley rule through its knuckles, and each
//! wheel's drive held to the speed its place on the tractor asks.

use kn_math::DVec3;
use kn_physics::{BodyId, Drive, ExternalKind, JointId, JointMotion, RowSide, World};
use kn_terrain_world::GRAVITY;
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters};

use super::tractor::{AXLES, GAUGE, MASS, STEER, Tractor};
use crate::terrain::tillage::{GAIN, LOCK, SOFT, SPEED, START, wrap};

/// Each wheel's drive, N·m s/rad: stiff, so it holds its wheel to the speed asked whatever the soil takes (an engine
/// on its governor through a fixed gear, its power far over what the tyres can put down on loam).
const MOTOR: f64 = 1.0e5;
/// How fast the steering takes up a miss in a knuckle's angle, 1/s, and its fastest turn, rad/s: hydrostatic steering
/// turns lock to lock (100°) in about 3 s.
const STEERING: f64 = 10.0;
const SLEW: f64 = 0.6;
/// How long it takes to pull away once set down, s: the eased start's greatest acceleration, `π V / (2 T)`, is then
/// 0.79 m/s², under a tenth of g, as a driver lets a loaded tractor's clutch in, and well under the 2 m/s² that would
/// lift its front off its tyres with a mounted plough hung behind.
const PULL_AWAY: f64 = 5.0;

/// A wheel: its body, its hub, where its centre stands in the tractor's frame and its tyre's free radius.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Wheel {
    pub(super) body: BodyId,
    pub(super) hub: JointId,
    pub(super) place: DVec3,
    pub(super) radius: f64,
}

impl Wheel {
    /// Its slip over the last step: `1 − V / (ω r)` for its centre's speed `V` along its heading (level, square to its
    /// axle), its spin `ω` and its free radius `r`.
    pub(super) fn slip(&self, world: &World) -> Option<f64> {
        let pose = world.pose(self.body)?;
        let (v, w) = world.velocity(self.body)?;
        let axle = pose.rotation * DVec3::Z;
        let heading = DVec3::Y.cross(axle).normalize_or_zero();
        let rolled = -w.dot(axle) * self.radius;
        (rolled.abs() > 1e-3).then(|| 1.0 - v.dot(heading) / rolled)
    }
}

impl Tractor {
    /// Moves its place on its path on, lets the crane go over its first `START` seconds and then pulls away over
    /// `PULL_AWAY`, steers it, and sets each wheel's drive. False where its frame is gone.
    pub(super) fn drive(&mut self, world: &mut World) -> bool {
        let Some(pose) = world.pose(self.frame) else { return false };
        let h = world.settings().step.value();
        self.time += h;
        let eased = |t: f64| 0.5 - 0.5 * libm::cos(core::f64::consts::PI * t.clamp(0.0, 1.0));
        let ease = eased(self.time / START);
        let speed = SPEED * eased((self.time - START) / PULL_AWAY);
        self.s += speed * h;
        while self.s >= self.path.length(self.lap) {
            self.s -= self.path.length(self.lap);
            self.lap = self.lap.wrapping_add(1);
        }
        self.working = self.path.at(self.lap, self.s).4;
        let point = pose.transform_point(self.balance);
        let lift = [RowSide::Body { body: self.frame, force: DVec3::Y, point, moment: DVec3::ZERO }];
        let cap = MASS * GRAVITY * (1.0 - ease);
        let mut ok = world.set_external_row_sides(self.crane, &lift)
            && world.set_external_row(self.crane, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 });
        let (along, angle) = self.aim(world, speed);
        // The driver keeps to the place on the path as T4's machines do, taking up a miss along it at `GAIN`.
        let u = speed + GAIN * along;
        let base = AXLES[1] - AXLES[0];
        let tan = libm::tan(angle);
        // The turn the knuckles stand at now, each read back through its own Ackermann angle and the two averaged:
        // the wheels are driven for the turn the tractor makes, not the one it is steering toward.
        let mut steered = 0.0;
        for (k, (joint, row)) in self.knuckles.iter().enumerate() {
            let across = if k == 0 { -GAUGE } else { GAUGE };
            let want = libm::atan(base * tan / (base + across * tan));
            let now = match world.joint_motion(*joint) {
                Some(JointMotion::Turning { angle, .. }) => angle.value(),
                _ => 0.0,
            };
            let t = libm::tan(now);
            steered += 0.5 * base * t / (base - across * t);
            let rate = ((want - now) * STEERING).clamp(-SLEW, SLEW);
            let side = [RowSide::Joint { joint: *joint, j: DVec3::X }];
            ok &= world.set_external_row_sides(*row, &side)
                && world.set_external_row(*row, ExternalKind::Bounded { cap: STEER, slope: 0.0, rate });
        }
        let tan = steered;
        let yaw = u * tan / base;
        for (n, wheel) in self.wheels.iter().enumerate() {
            // The wheel's centre's speed along its heading, were the tractor turning about its rear axle at `yaw`.
            let r = wheel.place - DVec3::X * AXLES[0];
            let v = DVec3::new(u, 0.0, 0.0) + DVec3::Y.cross(r) * yaw;
            let turned = if n >= 2 {
                let across = wheel.place.z;
                let w = libm::atan(base * tan / (base + across * tan));
                DVec3::new(libm::cos(w), 0.0, -libm::sin(w))
            } else {
                DVec3::X
            };
            let rate = -v.dot(turned) / wheel.radius;
            let drive = Drive::Torque {
                torque: NewtonMeters::new(MOTOR * rate),
                damping: NewtonMeterSecondsPerRadian::new(MOTOR),
            };
            // The driveline owns its shafts' drives.
            if self.power.is_none() {
                world.set_joint_drive(wheel.hub, drive);
            }
        }
        if let Some(p) = &mut self.power {
            let (v, _) = world.velocity(self.frame).unwrap_or((DVec3::ZERO, DVec3::ZERO));
            p.lock(self.working);
            p.before(world, Some(u), v.dot(pose.rotation * DVec3::X), h);
        }
        ok
    }

    /// The path's point `d` m on from the driver's place.
    fn ahead(&self, d: f64) -> (f64, f64, f64, f64, bool) {
        let (mut lap, mut s) = (self.lap, self.s + d);
        while s >= self.path.length(lap) {
            s -= self.path.length(lap);
            lap = lap.wrapping_add(1);
        }
        self.path.at(lap, s)
    }

    /// The Stanley rule (Hoffmann, Tomlin, Montemerlo and Thrun, "Autonomous automobile trajectory tracking for
    /// off-road driving", American Control Conference, 2007), as T4's tractors steer: the front axle's miss along its
    /// path and the steering angle, within the lock.
    fn aim(&self, world: &World, speed: f64) -> (f64, f64) {
        let Some(pose) = world.pose(self.frame) else { return (0.0, 0.0) };
        let [rear, front] = AXLES;
        let base = front - rear;
        let (x, z, heading, turn, _) = self.ahead(front);
        let (sin, cos) = (libm::sin(heading), libm::cos(heading));
        // Read at the ground under the front axle, which the frame's pitch on its tyres about the rear tyres' ground
        // hardly moves along the path, so the bounce does not reach the speed asked of the wheels.
        let low = self.wheels.first().map_or(0.0, |w| w.place.y - w.radius);
        let axle = pose.transform_point(DVec3::new(front, low, 0.0));
        let miss = DVec3::new(x - axle.x, 0.0, z - axle.z);
        let (along, across) = (miss.dot(DVec3::new(cos, 0.0, -sin)), miss.dot(DVec3::new(-sin, 0.0, -cos)));
        let f = pose.transform_point(DVec3::X) - pose.position;
        let facing = libm::atan2(-f.z, f.x);
        let angle = wrap(heading - facing) + libm::atan(GAIN * across / (speed + SOFT)) + libm::atan(base * turn);
        (along, angle.clamp(-LOCK.to_radians(), LOCK.to_radians()))
    }
}
