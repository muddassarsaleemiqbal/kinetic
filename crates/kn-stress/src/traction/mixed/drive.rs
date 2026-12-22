//! A pickup's driver: its place along its lane and its speed there, a stop once a lap, its steering by the Stanley
//! rule through its knuckles, each wheel's drive held to the speed its place on the pickup asks, and its brakes.

use kn_math::DVec3;
use kn_physics::{Drive, ExternalKind, JointMotion, RowSide, World};
use kn_terrain_world::GRAVITY;
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters};

use super::vehicle::{AXLES, MASS, Pickup, TRACK};
use crate::terrain::mud::SPEED;
use crate::terrain::steering::{Aim, stanley};

/// How long the crane takes to let it down, s, already rolling at its speed: let down standing on the wet clay, a
/// pickup sinks to its rims' depth for its whole weight there and bogs as it pulls away, as a pickup left standing in
/// deep mud does. And how long it takes to pull away from its stop, s: the eased start's greatest acceleration, `π V /
/// (2 T)`, is 2.6 m/s², a brisk start for a pickup.
pub(super) const LOWER: f64 = 2.0;
const PULL: f64 = 3.0;
/// Where it stops once a lap, m round its lane from the start of its first straight: with its middle at 40 m along
/// the field, on the asphalt past the first raised crossing and short of the gravel.
pub(super) const STOP: f64 = 22.0;
/// How hard it brakes for the stop, m/s²: the comfortable deceleration road design takes for drivers stopping
/// (3.4 m/s², AASHTO, *A Policy on Geometric Design of Highways and Streets*, 2018, §3.2.2); how long it waits there,
/// s; and how fast its brakes take up a miss in its speed while it slows, 1/s.
const DECEL: f64 = 3.4;
pub(super) const HOLD: f64 = 1.5;
const TAKE_UP: f64 = 2.0;
/// The brakes' share at each front wheel and each rear one: a 60/40 split front to rear, as a pickup's proportioning
/// gives for its weight moving forward as it slows (Gillespie, "Fundamentals of Vehicle Dynamics", SAE, 1992, ch. 3).
const FRONT_BRAKE: f64 = 0.3;
const REAR_BRAKE: f64 = 0.2;
/// The brakes' hold while it waits, as a share of its weight at the tyres' radius: half a g, past what
/// any slope on the field asks.
const HELD: f64 = 0.5;
/// Each wheel's drive, N·m·s/rad: it holds its wheel to the speed asked, as an engine on its governor through a fixed
/// gear does.
const MOTOR: f64 = 5.0e3;
/// How fast the steering takes up a miss in a knuckle's angle, 1/s, its fastest turn, rad/s (a pickup's power
/// steering turns lock to lock in about a second and a half), its torque at the knuckle, N·m, and the lock, rad.
const STEERING: f64 = 10.0;
const SLEW: f64 = 1.0;
const STEER: f64 = 5.0e3;
const LOCK: f64 = 0.61;

/// How far ahead of the pickup its place on the lane may run, m: past it the place waits for the pickup, so a driver
/// pulling away in the mud, his wheels slipping, asks his wheels for a fifth more than his speed at most (Stanley's
/// gain, 2 /s, on half a metre) and not for the time he has lost.
const LEAD: f64 = 0.5;

/// What the driver is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Phase {
    /// Driving round at its speed.
    #[default]
    Cruising,
    /// Pulling away, for so long, s.
    Pulling(f64),
    /// Braking for its stop.
    Stopping,
    /// Waiting at its stop on its brakes, for so long, s.
    Holding(f64),
}

impl Phase {
    /// A number for it, for the site's hash.
    pub(super) fn code(self) -> u64 {
        match self {
            Self::Cruising => 0,
            Self::Pulling(t) => 1 ^ t.to_bits().rotate_left(3),
            Self::Stopping => 3,
            Self::Holding(t) => 4 ^ t.to_bits().rotate_left(3),
        }
    }
}

impl Pickup {
    /// Moves its place on its lane on, lets the crane go over its first `LOWER` seconds, steers it, and sets each
    /// wheel's drive and brake. False where its body is gone or the world refused a row.
    pub(super) fn drive(&mut self, world: &mut World) -> bool {
        let Some(pose) = world.pose(self.body) else { return false };
        let h = world.settings().step.value();
        self.time += h;
        let eased = |t: f64| 0.5 - 0.5 * libm::cos(core::f64::consts::PI * t.clamp(0.0, 1.0));
        let (x, z, heading, _) = self.lane.at(self.s + AXLES[1]);
        let axle = pose.transform_point(DVec3::X * AXLES[1]);
        let lead = (x - axle.x) * libm::cos(heading) - (z - axle.z) * libm::sin(heading);
        let speed = self.plan(h, lead, eased);
        let point = pose.transform_point(self.balance);
        let lift = [RowSide::Body { body: self.body, force: DVec3::Y, point, moment: DVec3::ZERO }];
        let cap = MASS * GRAVITY * (1.0 - eased(self.time / LOWER));
        let mut ok = world.set_external_row_sides(self.crane, &lift)
            && world.set_external_row(self.crane, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 });
        let (x, z, heading, turn) = self.lane.at(self.s + AXLES[1]);
        let (angle, u) = stanley(pose, AXLES, Aim { x, z, heading, turn }, speed);
        let tan = self.steer(world, angle.clamp(-LOCK, LOCK), &mut ok);
        let (v, _) = world.velocity(self.body).unwrap_or((DVec3::ZERO, DVec3::ZERO));
        let rolling = v.dot(pose.rotation * DVec3::X);
        let braking = match self.phase {
            Phase::Holding(_) => Some(HELD * GRAVITY),
            Phase::Stopping => Some((DECEL + TAKE_UP * (rolling - u)).max(0.0)),
            Phase::Pulling(_) | Phase::Cruising => None,
        };
        self.wheels_to(world, u, tan, braking);
        if let Some(p) = &mut self.power {
            p.before(world, braking.is_none().then_some(u), rolling, h);
        }
        ok
    }

    /// Moves its place on along its lane at the speed of its phase, unless it stands `LEAD` ahead of the pickup
    /// (`lead`), and the phase on; the planned speed, m/s.
    fn plan(&mut self, h: f64, lead: f64, eased: impl Fn(f64) -> f64) -> f64 {
        let length = self.lane.length();
        let to_stop = (STOP - self.s).rem_euclid(length);
        let (phase, speed) = match self.phase {
            Phase::Pulling(t) if t + h >= PULL => (Phase::Cruising, SPEED),
            Phase::Pulling(t) => (Phase::Pulling(t + h), SPEED * eased((t + h) / PULL)),
            Phase::Cruising if to_stop <= SPEED * SPEED / (2.0 * DECEL) => {
                (Phase::Stopping, libm::sqrt(2.0 * DECEL * to_stop))
            }
            Phase::Cruising => (Phase::Cruising, SPEED),
            Phase::Stopping if to_stop <= 1e-4 || to_stop > 0.5 * length => (Phase::Holding(0.0), 0.0),
            Phase::Stopping => (Phase::Stopping, libm::sqrt(2.0 * DECEL * to_stop)),
            Phase::Holding(t) if t + h >= HOLD => (Phase::Pulling(0.0), 0.0),
            Phase::Holding(t) => (Phase::Holding(t + h), 0.0),
        };
        self.phase = phase;
        let ds = if phase == Phase::Stopping { (speed * h).min(to_stop) } else { speed * h };
        if lead < LEAD {
            self.s += ds;
        }
        speed
    }

    /// Turns the knuckles toward the front axle's `angle`, each about the one centre (Ackermann's geometry), at the
    /// steering's rate; the tangent of the turn they stand at now, read back through their two angles and averaged,
    /// so that the wheels are driven for the turn the pickup makes, not the one it steers toward.
    fn steer(&self, world: &mut World, angle: f64, ok: &mut bool) -> f64 {
        let base = AXLES[1] - AXLES[0];
        let tan = libm::tan(angle);
        let mut steered = 0.0;
        for (k, (joint, row)) in self.knuckles.iter().enumerate() {
            let across = if k == 0 { -TRACK } else { TRACK };
            let want = libm::atan(base * tan / (base + across * tan));
            let now = match world.joint_motion(*joint) {
                Some(JointMotion::Turning { angle, .. }) => angle.value(),
                _ => 0.0,
            };
            let t = libm::tan(now);
            steered += 0.5 * base * t / (base - across * t);
            let rate = ((want - now) * STEERING).clamp(-SLEW, SLEW);
            let side = [RowSide::Joint { joint: *joint, j: DVec3::X }];
            *ok &= world.set_external_row_sides(*row, &side)
                && world.set_external_row(*row, ExternalKind::Bounded { cap: STEER, slope: 0.0, rate });
        }
        steered
    }

    /// Sets each wheel's drive to the speed its place asks of it at `u` along the pickup's heading and the turn whose
    /// tangent is `tan`, as its axles geared together are on a straight with their differentials free in a turn; or,
    /// `braking` at so many m/s², frees the drives and brakes it, front to rear by the brakes' split.
    fn wheels_to(&mut self, world: &mut World, u: f64, tan: f64, braking: Option<f64>) {
        let base = AXLES[1] - AXLES[0];
        let yaw = u * tan / base;
        let powered = self.power.is_some();
        for (n, (wheel, tyre)) in self.wheels.iter().zip(&mut self.tyres).enumerate() {
            let front = n >= 2;
            let drive = if let Some(a) = braking {
                let share = if front { FRONT_BRAKE } else { REAR_BRAKE };
                tyre.tyre_mut().set_brake(NewtonMeters::new(share * MASS * a * wheel.radius));
                Drive::Torque { torque: NewtonMeters::new(0.0), damping: NewtonMeterSecondsPerRadian::new(0.0) }
            } else {
                tyre.tyre_mut().set_brake(NewtonMeters::new(0.0));
                // The wheel's centre's speed along its heading, were the pickup turning about its rear axle at `yaw`.
                let r = wheel.place - DVec3::X * AXLES[0];
                let v = DVec3::new(u, 0.0, 0.0) + DVec3::Y.cross(r) * yaw;
                let heading = if front {
                    let w = libm::atan(base * tan / (base + wheel.place.z * tan));
                    DVec3::new(libm::cos(w), 0.0, -libm::sin(w))
                } else {
                    DVec3::X
                };
                let rate = -v.dot(heading) / wheel.radius;
                Drive::Torque {
                    torque: NewtonMeters::new(MOTOR * rate),
                    damping: NewtonMeterSecondsPerRadian::new(MOTOR),
                }
            };
            // The driveline owns its shafts' drives.
            if !powered {
                world.set_joint_drive(wheel.hub, drive);
            }
        }
    }
}
