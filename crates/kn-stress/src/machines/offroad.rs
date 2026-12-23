//! Bench 4's four-wheel drive (`machines-drivetrain.md` §5.2): a pickup on its wishbones and its four tyres, a 2.0 L petrol four, a clutch
//! and first gear, and one of two transfer cases, on a hill, on snow, and over crossed humps.
//!
//! - **Part-time** ([`TransferCase`]): the rear axle always, the front one locked to it on asking, and a low range of 2.64. Locked, the two
//!   axles turn together whatever their ways are. On snow the tyres slip the difference off. On a dry road in a tight turn the front has
//!   further to go than the rear, the shafts wind up against each other until a tyre gives, and the engine pays for it.
//! - **Full-time**: a differential between the axles with a viscous coupling across it, which a lever can lock. A bevel one gives each axle half; a planetary
//!   one gives the rear, which has more of the weight up a hill, 60 % by its teeth.
//! - **The rear axle** has a locker. Over humps that hang one wheel at each end, an open axle's torque runs out through the wheel in the air,
//!   both ends at once, and it takes the locker to go on.
//!
//! The gear and the axles' ratio stand together before the case, so its shafts turn as its wheels do.

use core::f64::consts::PI;

use kn_couple_machines::DrivelineLink;
use kn_couple_traction::{Road, RoadPoint, Tyre};
use kn_drivetrain::clutch::Clutch;
use kn_drivetrain::differential::{Bias, Differential};
use kn_drivetrain::transfer::{Range, TransferCase};
use kn_drivetrain::{Driveline, Handle, Shaft};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
use kn_math::DVec3;
use kn_physics::JointId;
use kn_units::{NewtonMeters, RadiansPerSecond};

use super::car::make;
use crate::lod::car::{Car, dry};
use crate::lod::power::{shaft, turning};

const DT: f64 = 1.0 / 240.0;
const RPM: f64 = PI / 30.0;
/// Its dampers, N·s/m, and its tyres' radius under its weight, m.
const DAMPING: f64 = 4_500.0;
/// First gear and the axles', and the low range.
const FIRST: f64 = 4.1 * 4.1;
const LOW: f64 = 2.64;
/// What the case's dogs go in within, rad/s at the wheels.
const DOG: f64 = 1.5;
/// The viscous coupling's drag, N·m a rad/s (estimate: some 300 N·m with one axle spinning at 10 rad/s).
const VISCOUS: f64 = 30.0;
/// The planetary centre differential's share to the rear.
const REAR: f64 = 0.6;
/// The clutch, N·m, the engine's idle, rad/s, what it stalls under, and the starter's torque, N·m, up to a speed.
const GRIPS: f64 = 320.0;
const IDLE: f64 = 850.0 * RPM;
const STALLS: f64 = 300.0 * RPM;
const STARTER: (f64, f64) = (120.0, 450.0 * RPM);
/// Each shaft's inertia, kg·m²: the crank with its flywheel, the box's input, and the three at the wheels' speed.
const SHAFTS: [f64; 5] = [0.20, 0.02, 0.10, 0.10, 0.10];
/// The brakes' torque at a wheel, N·m.
const BRAKES: f64 = 2_500.0;
/// Where the hill begins, m, and over how far it bends up to its slope.
const FOOT: (f64, f64) = (5.0, 4.0);
/// The humps: where they begin and end, m, how high, m, and how long a wave, m: twice the wheelbase, so that they cross.
const HUMPS: (f64, f64, f64, f64) = (6.0, 24.0, 0.25, 6.0);

/// What it stands on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Ground {
    /// Dry asphalt.
    #[default]
    Dry,
    /// Packed snow.
    Snow,
    /// Dry, with humps under its left wheels where its right ones have hollows.
    Humps,
}

impl Ground {
    /// All of them, in the bench's order.
    pub const ALL: [Self; 3] = [Self::Dry, Self::Snow, Self::Humps];

    /// Its name on a panel.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Dry => "dry road",
            Self::Snow => "packed snow",
            Self::Humps => "crossed humps",
        }
    }

    /// Its friction over a dry road's: packed snow gives a tyre some 0.25 (Gillespie, *Fundamentals of Vehicle Dynamics*, 1992, ch. 3).
    const fn grip(self) -> f64 {
        if matches!(self, Self::Snow) { 0.28 } else { 1.0 }
    }
}

/// Which transfer case it has.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Case {
    /// The part-time one.
    #[default]
    PartTime,
    /// The full-time one.
    FullTime,
    /// A full-time one with a planetary differential: 60 % to the rear.
    Uneven,
}

/// The hill it is to climb.
#[derive(Clone, Copy, Debug)]
struct Hill {
    ground: Ground,
    slope: f64,
}

impl Hill {
    /// Its height and slope at `at`.
    fn lies(&self, at: DVec3) -> (f64, f64) {
        let (foot, bend) = FOOT;
        let on = ((at.x - foot) / bend).max(0.0);
        // A parabola up to the slope, then straight.
        let (mut y, mut dy) = if on < 1.0 {
            (0.5 * self.slope * bend * on * on, self.slope * on)
        } else {
            (self.slope * bend * (on - 0.5), self.slope)
        };
        let (from, to, high, long) = HUMPS;
        if self.ground == Ground::Humps && (from..to).contains(&at.x) {
            let k = 2.0 * PI / long;
            let side = -at.z.signum();
            y += side * high * libm::sin(k * (at.x - from));
            dy += side * high * k * libm::cos(k * (at.x - from));
        }
        (y, dy)
    }
}

impl Road for Hill {
    fn under(&self, at: DVec3) -> Option<RoadPoint> {
        let (y, dy) = self.lies(at);
        let point = dry(DVec3::new(at.x, y, at.z), DVec3::new(-dy, 1.0, 0.0).normalize());
        Some(RoadPoint { grip: self.ground.grip(), ..point })
    }
}

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct OffroadReading {
    /// Time, s.
    pub time: f64,
    /// Its speed, km/h, how far it has come along `x`, m, and the slope it stands on.
    pub going: (f64, f64, f64),
    /// The engine's speed, r/min, its torque, N·m, and whether it stands.
    pub engine: (f64, f64, bool),
    /// The case's range, none a neutral, and whether the front axle is locked to the rear.
    pub case: (Option<bool>, bool),
    /// What the rear axle and the front one take from the case, N·m at the wheels; under none where it holds the car back.
    pub axles: [f64; 2],
    /// Each tyre's load, kN: front left, front right, rear left, rear right.
    pub loads: [f64; 4],
    /// How much faster each turns than the car goes, m/s.
    pub spins: [f64; 4],
}

enum Between {
    Part(Handle<TransferCase>),
    Full(Handle<Differential>),
}

/// The four-wheel drive.
pub struct Offroad {
    car: Car,
    line: Driveline,
    link: DrivelineLink,
    joints: Vec<JointId>,
    engine: Engine,
    idle: Governor,
    crank: Shaft,
    input: Shaft,
    clutch: Handle<Clutch>,
    between: Between,
    ends: [Handle<Differential>; 2],
    hill: Hill,
    case: Case,
    low: bool,
    wheel: f64,
    aim: f64,
    foot: f64,
    /// The clutch pedal up, 0 to 1, and whether the starter turns.
    up: f64,
    cranks: bool,
    torque: f64,
    reading: OffroadReading,
}

/// Whether the car, going along `+x`, has its shafts turn backward about `+z`: they do.
const AHEAD: f64 = -1.0;

impl Offroad {
    /// Its engine, to read.
    #[must_use]
    pub const fn engine(&self) -> &Engine {
        &self.engine
    }

    /// The car at the foot of a `slope` of `ground`, its engine idling, in two-wheel drive and high range. `None` if a part cannot be built.
    #[must_use]
    pub fn new(case: Case, ground: Ground, slope: f64) -> Option<Self> {
        let mut car = Car::steered(0.0, DAMPING)?;
        let mut line = Driveline::new();
        let mut joints = Vec::new();
        for (k, inertia) in SHAFTS.into_iter().enumerate() {
            let at = DVec3::X * (0.3 * f64::from(u32::try_from(k).ok()?) - 0.6);
            joints.push(shaft(&mut car, at, inertia, if k == 0 { AHEAD * IDLE } else { 0.0 })?.1);
        }
        joints.extend(car.vehicle.wheels.iter().map(|w| w.hub));
        let [crank, input, centre, rear, front, fl, fr, rl, rr] = core::array::from_fn(|_| line.shaft());
        let clutch = Clutch::new(&mut line, crank, Some(input), make::plates(2.0, 0.12, 0.08, 0.35));
        let clutch = line.add(clutch);
        line.couple(&[(input, 1.0), (centre, -FIRST)]);
        let between = match case {
            Case::PartTime => {
                let made = TransferCase::new(&mut line, [centre, rear, front], LOW, RadiansPerSecond::new(DOG));
                Between::Part(line.add(made))
            }
            Case::Uneven => {
                let made = Differential::planetary(&mut line, centre, (rear, front), REAR, Bias::Open);
                Between::Full(line.add(made))
            }
            Case::FullTime => {
                let made = Differential::new(&mut line, centre, (rear, front), Bias::Viscous { damping: VISCOUS });
                Between::Full(line.add(made))
            }
        };
        let mut axle = |carrier: Shaft, sides: (Shaft, Shaft)| {
            let made = Differential::new(&mut line, carrier, sides, Bias::Open);
            line.add(made)
        };
        let ends = [axle(rear, (rl, rr)), axle(front, (fl, fr))];
        let link = DrivelineLink::new(&mut car.world, &mut line, &joints).ok()?;
        Some(Self {
            car,
            line,
            link,
            joints,
            engine: Engine::new(make::engine()?, 0.0, 101_325.0, 293.15, 363.15).ok()?,
            idle: Governor::placed(IDLE, 0.0, 0.2, 160.0, 4.0),
            crank,
            input,
            clutch,
            between,
            ends,
            hill: Hill { ground, slope },
            case,
            low: false,
            wheel: 0.0,
            aim: 0.0,
            foot: 0.0,
            up: 0.0,
            cranks: false,
            torque: 0.0,
            reading: OffroadReading::default(),
        })
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> OffroadReading {
        self.reading
    }

    /// What it was built with.
    #[must_use]
    pub const fn setting(&self) -> (Case, Ground, f64) {
        (self.case, self.hill.ground, self.hill.slope)
    }

    /// Has its driver hold `speed` m/s with the accelerator; none, and his foot is off it and the clutch out.
    pub fn go(&mut self, speed: f64) {
        self.aim = speed.max(0.0);
    }

    /// The speed its driver holds, m/s.
    #[must_use]
    pub const fn aim(&self) -> f64 {
        self.aim
    }

    /// Turns its steering wheel, 1 all the way left.
    pub fn steer(&mut self, share: f64) {
        self.wheel = share.clamp(-1.0, 1.0);
    }

    /// Where its steering wheel is.
    #[must_use]
    pub const fn wheel(&self) -> f64 {
        self.wheel
    }

    /// Asks the case for four-wheel drive, or its centre's lock, or lets that go.
    pub fn four(&mut self, on: bool) {
        match self.between {
            Between::Part(c) => {
                if let Some(c) = self.line.get_mut(c) {
                    c.four_wheel(on);
                }
            }
            Between::Full(d) => {
                if let Some(d) = self.line.get_mut(d) {
                    d.set_locked(on);
                }
            }
        }
    }

    /// Asks the part-time case for its low range or its high one; `false` where it has none.
    pub fn low(&mut self, on: bool) -> bool {
        let Between::Part(c) = self.between else { return false };
        if let Some(c) = self.line.get_mut(c) {
            c.shift(if on { Range::Low } else { Range::High });
            self.low = on;
        }
        true
    }

    /// Locks the rear axle's two wheels together, or lets them go.
    pub fn lock(&mut self, on: bool) {
        if let Some(d) = self.line.get_mut(self.ends[0]) {
            d.set_locked(on);
        }
    }

    /// Whether the rear axle is locked.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.line.get(self.ends[0]).is_some_and(Differential::locked)
    }

    /// How fast its wheels turn, r/min: front left, front right, rear left, rear right.
    #[must_use]
    pub fn wheels(&self) -> Vec<f64> {
        self.car.vehicle.wheels.iter().map(|w| AHEAD * turning(&self.car.world, w.hub).1 / RPM).collect()
    }

    /// Turns the key: the starter turns a stalled engine.
    pub const fn start(&mut self) {
        self.cranks = true;
    }

    /// Shaft `s`'s angle and speed, the way it drives the car on.
    fn turns(&self, s: Shaft) -> (f64, f64) {
        let (angle, rate) = self.joints.get(s.index()).map_or((0.0, 0.0), |&j| turning(&self.car.world, j));
        (AHEAD * angle, AHEAD * rate)
    }

    fn speed(&self) -> f64 {
        let (pose, v, _) = self.car.motion();
        v.dot(pose.rotation * DVec3::X)
    }

    /// The driver's feet for the coming step.
    fn feet(&mut self, crank: f64, input: f64) {
        let missing = self.aim - self.speed();
        let goes = self.aim > 0.0 && crank > STALLS;
        self.foot = if goes { (0.8 * missing).clamp(0.0, 1.0) } else { 0.0 };
        // Up as the engine takes it, all the way once the two sides meet; down again only to stand.
        let met = self.up >= 1.0 || (input > 0.7 * IDLE && (crank - input).abs() < 5.0);
        let bite = ((crank - 1.1 * IDLE) / (1.5 * IDLE)).clamp(0.0, 1.0);
        self.up = match (goes, met) {
            (false, _) => 0.0,
            (true, true) => 1.0,
            (true, false) => bite,
        };
        if goes && !met {
            // Pulling away he gives it gas for it.
            self.foot = self.foot.max(0.35);
        }
        if let Some(c) = self.line.get_mut(self.clutch) {
            let full = c.clamp_for(NewtonMeters::new(GRIPS));
            c.set_clamp(full * self.up);
        }
        self.car.brakes(if self.aim > 0.0 && missing > -1.0 { 0.0 } else { BRAKES });
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let (theta, crank) = self.turns(self.crank);
        let input = self.turns(self.input).1;
        self.feet(crank, input);
        let stands = crank < STALLS && !self.cranks;
        let demand = if stands { 0.0 } else { self.idle.update(crank, DT).max(self.foot) };
        let mut i = Inputs::warm(theta, crank, DT, demand);
        i.fuel_on = !stands && crank < 6_000.0 * RPM;
        let out = self.engine.step(&i);
        let starter = if self.cranks { STARTER.0 } else { 0.0 };
        self.cranks &= crank < STARTER.1;
        self.line.apply(self.crank, AHEAD * (out.torque + starter), out.damping);
        self.car.steer(self.wheel);
        self.link.before(&mut self.car.world, &mut self.line);
        self.car.go(&self.hill);
        self.link.after(&self.car.world, &mut self.line);
        self.torque += (out.torque - out.damping * crank - self.torque) * DT / 0.1;
        self.reading.time += DT;
        self.read();
    }

    fn read(&mut self) {
        let (pose, _, _) = self.car.motion();
        let speed = self.speed();
        let crank = self.turns(self.crank).1;
        let case = match self.between {
            Between::Part(c) => self.line.get(c).map_or((None, false), |c| {
                let range = match c.range() {
                    Range::High => Some(false),
                    Range::Low => Some(true),
                    Range::Neutral => None,
                };
                (range, c.four())
            }),
            Between::Full(d) => (Some(false), self.line.get(d).is_some_and(Differential::locked)),
        };
        let took = |d: Handle<Differential>| {
            self.line.get(d).map_or(0.0, |d| AHEAD * d.wheel_torques().map(|t| t.value()).iter().sum::<f64>())
        };
        let axles = self.ends.map(took);
        let mut loads = [0.0; 4];
        let mut spins = [0.0; 4];
        for (at, t) in loads.iter_mut().zip(self.car.tyres()) {
            *at = 1e-3 * t.load().value();
        }
        for ((at, w), t) in spins.iter_mut().zip(&self.car.vehicle.wheels).zip(self.car.tyres()) {
            *at = AHEAD * turning(&self.car.world, w.hub).1 * w.radius.value() - over(t, &self.car, speed);
        }
        let r = &mut self.reading;
        r.going = (3.6 * speed, pose.position.x, self.hill.lies(pose.position).1);
        r.engine = (crank / RPM, self.torque, crank < STALLS);
        (r.case, r.axles, r.loads, r.spins) = (case, axles, loads, spins);
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

/// How fast the road goes by under a wheel: its own middle's way ahead.
fn over(tyre: &Tyre, car: &Car, speed: f64) -> f64 {
    let ahead = car.motion().0.rotation * DVec3::X;
    car.world.velocity(tyre.wheel()).map_or(speed, |(v, _)| v.dot(ahead))
}

#[cfg(test)]
mod tests;
