//! A random vehicle on random ground, driven at random, for the fuzzer (`crate::fuzz`): its mass, shape, balance, dampers, driven axles and engine drawn round one of the bench's four, on rolling,
//! patchy ground. Whatever is asked of it, its energy is never more than it started with and its engine has given.

use kn_couple_traction::{Plane, Road, RoadPoint};
use kn_math::DVec3;
use kn_suspension::hands::Ask;
use kn_units::{NewtonMeters, Radians};

use super::build::Car;
use super::design::{Design, Kind};
use crate::fuzz::Trial;
use crate::hash::Hasher;
use crate::rng::Rng;

const G: f64 = 9.806_65;
/// How fast its driven wheels can be turned, m/s.
const TOP: f64 = 90.0;
/// The world's steps in one of the fuzzer's: its 240 drive for four seconds. How often its driver changes their mind, in the fuzzer's.
const BEATS: u32 = 4;
const HOLDS: u32 = 24;
/// The most a driver's arms put into the wheel, W: 38 N·m at a turn and a half a second.
const HANDS: f64 = 360.0;
/// What its energy may read past what it can have: a share, and a lift of all of it, m (the springs it was set down on).
const SPARE: (f64, f64) = (0.05, 0.1);

/// Ground in three crossing waves, each `[height, across x, across z, phase]` (m, rad/m, rad/m, rad), and patches of grip.
#[derive(Clone, Copy, Debug, Default)]
struct Rolling {
    waves: [[f64; 4]; 3],
    patches: u64,
}

impl Rolling {
    fn draw(rng: &mut Rng) -> Self {
        let mut waves = [[0.0; 4]; 3];
        if rng.chance(0.75) {
            for wave in &mut waves {
                let long = rng.log_range(1.5, 60.0);
                let (k, way) = (core::f64::consts::TAU / long, rng.range(0.0, core::f64::consts::TAU));
                let height = long * rng.log_range(5e-4, 0.03);
                *wave = [height, k * libm::cos(way), k * libm::sin(way), rng.range(0.0, core::f64::consts::TAU)];
            }
        }
        Self { waves, patches: if rng.chance(0.6) { rng.next_u64() | 1 } else { 0 } }
    }

    /// Its height at `(x, z)`, never below the slab the body falls on, and level where the vehicle is set down.
    fn height(&self, x: f64, z: f64) -> f64 {
        let from = ((libm::hypot(x, z) - 6.0) / 12.0).clamp(0.0, 1.0);
        let rises = from * from * (3.0 - 2.0 * from);
        rises * self.waves.iter().map(|[h, kx, kz, at]| h * (1.0 + libm::sin(kx * x + kz * z + at))).sum::<f64>()
    }

    /// The share of a dry road's grip there: 5 to 120 % in patches of 8 by 2 m.
    fn grip(&self, x: f64, z: f64) -> f64 {
        if self.patches == 0 {
            return 1.0;
        }
        let mut h = Hasher::default();
        h.u64(self.patches);
        h.f64((x / 8.0).floor());
        h.f64((z / 2.0).floor());
        Rng::new(h.finish()).log_range(0.05, 1.2)
    }
}

impl Road for Rolling {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        const D: f64 = 1e-3;
        let h = |dx: f64, dz: f64| self.height(at.x + dx, at.z + dz);
        let slope = |a: f64, b: f64| (a - b) / (2.0 * D);
        let (sx, sz) = (slope(h(D, 0.0), h(-D, 0.0)), slope(h(0.0, D), h(0.0, -D)));
        let mut road = Plane::slope(Radians::new(0.0)).road;
        road.point = DVec3::new(at.x, h(0.0, 0.0), at.z);
        road.normal = DVec3::new(-sx, 1.0, -sz).normalize();
        road.grip = self.grip(at.x, at.z);
        Some(road)
    }
}

/// A vehicle under test.
pub(crate) struct Wild {
    car: Car,
    ground: Rolling,
    rng: Rng,
    /// The throttle (back below zero), the brake and the wheel, as last asked.
    asked: [f64; 3],
    /// What it can have by now, J.
    can: f64,
    made: String,
}

/// One of the bench's vehicles, its sizes and parts changed at random.
fn drawn(rng: &mut Rng) -> (Kind, Design) {
    let kind = rng.one(Kind::Sedan, &[Kind::Coupe, Kind::Pickup, Kind::Truck]);
    let d = kind.design();
    let mut dampers = d.dampers;
    for damper in &mut dampers {
        let times = rng.log_range(0.2, 3.0);
        *damper = [damper[0], damper[1] * times, damper[2] * times];
    }
    let driven = rng.one([1.0, 0.0], &[[0.0, 1.0], [0.4, 0.6]]);
    let design = Design {
        mass: d.mass * rng.range(0.7, if kind == Kind::Truck { 1.1 } else { 1.5 }),
        wheelbase: d.wheelbase * rng.range(0.75, 1.3),
        track: d.track * rng.range(0.85, 1.15),
        height: d.height * rng.range(0.8, 1.6),
        front: rng.range(0.35, 0.65),
        dampers,
        bars: d.bars.map(|b| b * rng.range(0.6, 1.2)),
        brakes: rng.range(0.4, 0.8),
        driven,
        power: d.power * rng.log_range(0.3, 4.0),
        ..d
    };
    (kind, design)
}

/// A random vehicle set rolling at up to 60 m/s.
pub(crate) fn wild(rng: &mut Rng) -> Result<Wild, String> {
    let (kind, design) = drawn(rng);
    let ground = Rolling::draw(rng);
    let speed = if rng.chance(0.3) { 0.0 } else { rng.range(0.0, 60.0) };
    let car = Car::new(design, (kn_math::DQuat::IDENTITY, None), speed)
        .ok_or_else(|| format!("the core refuses {design:?}"))?;
    let steep: f64 = ground.waves.iter().map(|w| w[0] * libm::hypot(w[1], w[2])).sum();
    let made = format!(
        "a {} of {:.0} kg, centre at {:.2} m, {:.0} kW on {:?}, at {speed:.0} m/s on ground as steep as {steep:.2}, patches {}",
        kind.name(),
        design.mass,
        design.height,
        design.power / 1e3,
        design.driven,
        ground.patches != 0
    );
    let mut wild = Wild { car, ground, rng: Rng::new(rng.next_u64()), asked: [0.0; 3], can: 0.0, made };
    wild.can = wild.has();
    Ok(wild)
}

impl Wild {
    /// Its energy, J: every body's motion and height.
    fn has(&self) -> f64 {
        let w = &self.car.world;
        let g = w.settings().g().value();
        let lifted: f64 = w.bodies().filter_map(|b| Some(w.mass(b)?.mass.value() * g * w.pose(b)?.position.y)).sum();
        w.kinetic_energy().value() + lifted
    }

    /// Its engine, brakes and steering as asked, and its engine's push, N.
    fn drive(&mut self) -> f64 {
        let [throttle, brake, wheel] = self.asked;
        let d = self.car.design;
        let rims = [0, 1, 2, 3].map(|n| self.car.rim(n));
        let fastest = rims.iter().fold(0.0, |a: f64, r| a.max(r.abs()));
        let left = (1.0 - fastest / TOP).clamp(0.0, 1.0);
        let push = throttle * left * (d.power / fastest.max(1.0)).min(0.5 * d.mass * G);
        let radius = self.car.corners.get(2).map_or(0.3, |c| c.tyre.size().free.value());
        self.car.drive(push * radius);
        for (n, c) in self.car.corners.iter_mut().enumerate() {
            let share = if n < 2 { d.brakes } else { 1.0 - d.brakes };
            let full = 0.8 * share * d.mass * G * c.tyre.size().free.value();
            c.tyre.set_brake(NewtonMeters::new(full * brake));
        }
        let steered = &mut self.car.steered;
        steered.ask = if wheel == 0.0 { Ask::Loose } else { Ask::Hold(steered.lock() * wheel) };
        push
    }

    /// How fast its engine turns its wheels, m/s at their rims.
    fn turned(&self) -> f64 {
        let axle = |n: usize| 0.5 * (self.car.rim(2 * n) + self.car.rim(2 * n + 1));
        let driven = self.car.design.driven;
        driven[0] * axle(0) + driven[1] * axle(1)
    }
}

impl Trial for Wild {
    fn step(&mut self, step: u32) -> Result<(), String> {
        if step.is_multiple_of(HOLDS) {
            let r = &mut self.rng;
            let part = r.range(0.0, 1.0);
            let throttle = r.one(0.0, &[1.0, part, -0.3]);
            let part = r.range(0.0, 1.0);
            let brake = r.one(0.0, &[0.0, 1.0, part]);
            self.asked = [throttle, brake, if r.chance(0.3) { 0.0 } else { r.range(-1.0, 1.0) }];
        }
        for _ in 1..BEATS {
            self.beat(step)?;
        }
        self.beat(step)
    }

    fn hash(&self, h: &mut Hasher) {
        h.world(&self.car.world);
    }
}

impl Wild {
    /// One of its world's steps, and its checks.
    fn beat(&mut self, step: u32) -> Result<(), String> {
        let (push, before) = (self.drive(), self.turned());
        let ground = self.ground;
        let fine = self.car.step(|_| ground);
        let (has, [v, w]) = (self.has(), self.car.motion());
        let at = self.car.pose().position;
        // Its wheels gain within a step what they are pushed by: the faster of its two ends, whichever way they go.
        let given = kn_math::det::max(push * before, push * self.turned());
        let helped = self.car.steered.steering.felt.power + HANDS;
        self.can += (kn_math::det::max(given, 0.0) + helped) * self.car.world.settings().step.value();
        if std::env::var_os("KN_FZ_SAY").is_some() {
            let loads: Vec<f64> = self.car.corners.iter().map(|c| c.tyre.load().value()).collect();
            println!(
                "{step} {:.2?} at {at:.2} going {v:.2} turning {w:.2}, loads {loads:.0?} N, {has:.0} of {:.0} J",
                self.asked, self.can
            );
            let world = &self.car.world;
            let parts: Vec<String> = world
                .bodies()
                .filter_map(|b| world.velocity(b))
                .map(|(u, spin)| format!("{:.1} {spin:.0}", u - v))
                .collect();
            println!("    {parts:?}");
            println!("    felt {:.3?}", self.car.steered.steering.felt);
            let body = world.pose(self.car.body).map_or(DVec3::X, |p| p.rotation * DVec3::X);
            let across = world.pose(self.car.body).map_or(DVec3::Z, |p| p.rotation * DVec3::Z);
            let steers = |k: Option<kn_physics::BodyId>| {
                let ahead = k.and_then(|k| world.pose(k)).map_or(DVec3::X, |p| p.rotation * DVec3::X);
                libm::atan2(-ahead.dot(across), ahead.dot(body)).to_degrees()
            };
            let two = [0, 1].map(|n| steers(self.car.corners.get(n).and_then(|c| c.knuckle)));
            println!(
                "    steers {two:.1?} degrees, rods {:.0?} N",
                self.car.steered.rods.iter().map(|r| r.force(world)).collect::<Vec<_>>()
            );
        }
        let fail = |what: String| Err(format!("{what}; {}", self.made));
        if !(fine && at.is_finite() && v.is_finite() && w.is_finite()) {
            return fail(format!("rows not set, or not finite: at {at}, {v}, {w}"));
        }
        if self.car.world.faults() > 0 {
            return fail(format!("{} tree faults", self.car.world.faults()));
        }
        let (share, lift) = SPARE;
        let most = self.can + share * self.can.abs() + lift * self.car.design.mass * G;
        if has > most {
            return fail(format!(
                "{has:.0} J where it can have {most:.0}, going {:.1} m/s, turning {:.1} rad/s",
                v.length(),
                w.length()
            ));
        }
        Ok(())
    }
}
