//! A live rear axle: one body with both wheels on it, under two leaf springs (`docs/catalogue/suspension-steering.md`: "wind-up and tramp from
//! real geometry"); and the engine that turns either kind of rear axle through its shafts.
//!
//! A leaf spring locates its axle too. Along and across it is stiff; and it is a beam clamped to the axle in its middle, so the torque that
//! turns the wheels turns the axle back in it, its nose up, against `k L² / 4` a spring (SAE HS-788, *Manual on Design and Application of Leaf
//! Springs*: `K a b`, `a` and `b` its two halves). An axle that turns back takes its share of the wheels' turning with it, and when the tyres slip it
//! springs forward again. On a wheel hung by itself the car's body takes that torque.

use kn_math::DVec3;
use kn_physics::{BodyId, Bushing, Drive, JointDesc, JointKind, JointMotion, World};
use kn_units::{
    Meters, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian, NewtonSecondsPerMeter, NewtonsPerMeter,
};

use super::build::{Car, Place, body};
use super::design::{Design, Spring};

/// Its housing, final drive and shafts beyond what a wheel's own holder weighs, kg; how far apart its springs stand, over the track; and how far off its
/// middle its mass lies fore and aft, m (estimates of a pickup's).
const HOUSING: f64 = 60.0;
const APART: f64 = 0.64;
const THICK: f64 = 0.13;
/// Its tube as drawn, m.
const TUBE: f64 = 0.14;
/// What a spring's eye and shackle hold it with along and across, N/m, and the share of critical its rubber and its leaves damp each way by.
const EYES: [f64; 2] = [3e6, 1e6];
const DAMPED: f64 = 0.05;

/// The axle.
#[derive(Clone, Copy, Debug)]
pub(super) struct Live {
    pub axle: BodyId,
    /// How far either side of its middle its springs stand, m.
    pub springs: f64,
}

/// How much more a vehicle's unsprung parts weigh with it, kg.
pub(super) const fn more(d: &Design) -> f64 {
    if d.live { HOUSING } else { 0.0 }
}

impl Live {
    /// Under the body `chassis`, whose centre is at `centre`, on wheels of a free radius `r0`.
    pub fn new(
        world: &mut World,
        (chassis, centre): (BodyId, DVec3),
        (d, r0): (&Design, f64),
        place: &Place,
    ) -> Option<Self> {
        let middle = DVec3::new(-0.5 * d.wheelbase, r0, 0.0);
        let [holder, _] = d.corner;
        let mass = 2.0 * holder + HOUSING;
        let half = 0.5 * d.track;
        let across = 2.0 * holder * half * half + HOUSING * half * half / 3.0;
        let ahead = place.tilt * DVec3::X * place.speed;
        let turning = [across, across, mass * THICK * THICK];
        let axle = body(
            world,
            (mass, DVec3::new(TUBE, TUBE, 0.8 * d.track)),
            turning,
            place.pose(middle),
            [ahead, DVec3::ZERO],
        )?;
        let [_, Spring::Leaf([long, width, thick, full, graded])] = d.springs else { return None };
        let leaf = kn_suspension::leaf::Leaf {
            length: Meters::new(long),
            width: Meters::new(width),
            thickness: Meters::new(thick),
            full,
            graded,
            friction: kn_suspension::leaf::DRY,
            held: 0.0,
        };
        let springs = 0.5 * APART * d.track;
        let [along, over] = EYES;
        let wind = 2.0 * leaf.rate().value() * long * long / 4.0;
        let yaw = 2.0 * along * springs * springs;
        let damping = |k: f64, m: f64| 2.0 * DAMPED * libm::sqrt(k * m);
        let bushing = Bushing {
            linear: [2.0 * along, 0.0, 2.0 * over].map(NewtonsPerMeter::new),
            linear_damping: [damping(2.0 * along, mass), 0.0, damping(2.0 * over, mass)]
                .map(NewtonSecondsPerMeter::new),
            angular: [0.0, yaw, wind].map(NewtonMetersPerRadian::new),
            angular_damping: [0.0, damping(yaw, across), damping(wind, turning[2])]
                .map(NewtonMeterSecondsPerRadian::new),
            ..Bushing::default()
        };
        let joint = JointDesc::new(JointKind::Bushing(bushing), middle - centre, DVec3::ZERO, DVec3::X);
        world.add_joint(chassis, axle, &joint).ok()?;
        Some(Self { axle, springs })
    }

    /// How far its nose has come up against the body, rad.
    pub fn wound(&self, world: &World, chassis: BodyId) -> f64 {
        let turned = |b| world.pose(b).map(|p| p.rotation);
        let (Some(axle), Some(body)) = (turned(self.axle), turned(chassis)) else { return 0.0 };
        kn_math::rotation_vector(body.inverse() * axle).z
    }
}

/// An engine and its shafts, all as they are at the wheels: what a kilogram of vehicle has of torque, N·m, of inertia, kg·m², and of
/// stiffness, N·m/rad (first gear of a pickup's or a saloon's; estimates), the share of critical those shafts damp by with the wheels on them, and how fast its
/// clutch is let in at, rad/s.
const PULLS: f64 = 2.4;
const TURNS: f64 = 0.027;
const TWISTS: f64 = 8.0;
const SOAKS: f64 = 0.02;
const REVS: f64 = 24.0;
/// How many times the engine's own torque its clutch holds.
const HOLDS: f64 = 1.8;

/// The engine behind a hard start.
#[derive(Clone, Copy, Debug)]
pub(super) struct Engine {
    /// How far its shafts are twisted, rad, and how fast it turns.
    twist: f64,
    rate: f64,
}

/// What a hard start shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Start {
    /// How far a live axle's nose is up, and has been at the most, rad.
    pub wound: [f64; 2],
    /// Half of what the rear tyres' load has swung through over the last half second, N, and the most of it so far.
    pub beats: [f64; 2],
    /// How long a rear tyre has been off the road, s.
    pub light: f64,
    /// The time it took to 30 km/h, s.
    pub took: Option<f64>,
}

impl Default for Engine {
    fn default() -> Self {
        Self { twist: 0.0, rate: REVS }
    }
}

impl Engine {
    /// The rear wheels' turning on their hubs, rolling ahead, rad/s.
    fn wheels(car: &Car) -> [f64; 2] {
        [2, 3].map(|n| match car.corners.get(n).and_then(|c| car.world.joint_motion(c.hub)) {
            Some(JointMotion::Turning { rate, .. }) => -rate.value(),
            _ => 0.0,
        })
    }

    /// The shafts' stiffness and damping, its inertia, and what the engine pulls with now.
    fn sizes(&self, d: &Design) -> [f64; 4] {
        let stiff = TWISTS * d.mass;
        let [_, wheel] = d.corner;
        // Both wheels' turning about their axle, on tyres of some 0.35 m.
        let damping = 2.0 * SOAKS * libm::sqrt(stiff * 2.0 * wheel * 0.1);
        let pull = (PULLS * d.mass).min(d.power / self.rate.abs().max(1.0));
        [stiff, damping, TURNS * d.mass, pull]
    }

    /// What the clutch holds, N·m at the wheels, where `torque` is past it.
    fn slips(car: &Car, torque: f64) -> Option<f64> {
        let most = HOLDS * PULLS * car.design.mass;
        (torque.abs() > most).then(|| most.copysign(torque))
    }

    /// Turns the rear hubs for a coming step, an open differential between them.
    pub fn prepare(&self, car: &mut Car, dt: f64) {
        let [stiff, damping, inertia, pull] = self.sizes(&car.design);
        let wheels = Self::wheels(car);
        // The shafts' torque at the step's end, `k (φ + dt Δ) + c Δ` with `Δ = Ω' − ω'`, the engine's own step in it.
        let g = damping + stiff * dt;
        let gives = 1.0 / (1.0 + g * dt / inertia);
        let still = (stiff * self.twist + g * (self.rate + dt * pull / inertia)) * gives;
        let [left, right] = wheels;
        let slips = Self::slips(car, still - 0.5 * g * gives * (left + right));
        for (n, other) in [(2, right), (3, left)] {
            let Some(c) = car.corners.get(n) else { continue };
            let (torque, damping) = match slips {
                Some(most) => (0.5 * most, 0.0),
                None => (0.5 * (still - 0.5 * g * gives * other), 0.25 * g * gives),
            };
            let drive = Drive::Torque {
                torque: NewtonMeters::new(-torque),
                damping: NewtonMeterSecondsPerRadian::new(damping),
            };
            car.world.set_joint_drive(c.hub, drive);
        }
    }

    /// After it: the engine and its shafts.
    pub fn finish(&mut self, car: &Car, dt: f64) {
        let [stiff, damping, inertia, pull] = self.sizes(&car.design);
        let [left, right] = Self::wheels(car);
        let wheels = 0.5 * (left + right);
        let g = damping + stiff * dt;
        let gives = 1.0 / (1.0 + g * dt / inertia);
        let through = (stiff * self.twist + g * (self.rate + dt * pull / inertia - wheels)) * gives;
        let slips = Self::slips(car, through);
        let torque = slips.unwrap_or(through);
        let rate = self.rate + dt / inertia * (pull - torque);
        self.twist = slips.map_or_else(|| self.twist + dt * (rate - wheels), |most| most / stiff);
        self.rate = rate;
    }
}
