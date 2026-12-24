//! The six tests run and read.

use kn_couple_traction::{Laid, Plane, Tread as Shoe, Tyre};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, Pose, World};
use kn_suspension::hands::{Ask, Foot};
use kn_tyre::road::road_grip;
use kn_tyre::season::{Season, Shod};
use kn_tyre::thermal::{LEGAL_DEPTH, Tread};
use kn_tyre::wet;
use kn_units::{Kelvin, Meters, MetersPerSecond, NewtonMeters, Pascals, Radians, Seconds};

use super::build::Car;
use super::course::{Lane, RADIUS, lanes, line};
use super::design::{Design, Kind};
use super::driver::{Bicycle, Channel, turned};
use super::ferry::{EDGE, Ferry, Quay};
use super::holed::{Flat, Holed};
use super::kerb::{Bent, Kerb, Struck};
use super::lines::Hoses;
use super::live::{Engine, Start};
use super::nuts::{Loose, Nuts};
use super::rusty::{self, Bumps, Bumpy, Springs};
use super::semi::{self, Carries, Semi};
use super::towed::{Aid, Asks, Latch, Pulled, Swings, Towed, Trailer, Watch};

const G: f64 = 9.806_65;
/// How long a test rolls or stands before it begins, s: a vehicle set down has settled on its springs.
const SETTLE: f64 = 1.5;
/// How long an air spring's valves may take to level a truck, s.
const LEVELS: f64 = 45.0;
/// The skidpad: its speed at the start, m/s, how fast that rises, m/s², and how far off the circle ends it, m.
const PAD: (f64, f64, f64) = (6.0, 0.25, 1.5);
/// The band of side acceleration its understeer gradient is read over, g: the straight part of ISO 4138's curve.
const LINEAR: [f64; 2] = [0.1, 0.4];
/// How long after its test is over a vehicle is left before it must be started again, s.
const AFTER: f64 = 3.0;
/// The water on a wet road, m.
const WATER: Meters = Meters::new(0.001);
/// Each brake's torque at a full pedal: this many times what would lock its wheel at rest.
const STRONG: f64 = 1.6;
/// The gust that sets what is towed swinging, a share of its weight, and how long it blows, s; how long it is watched for; and the
/// angle past which it has folded up against its car, rad.
const GUST: (f64, f64) = (0.08, 0.5);
const SWINGS: f64 = 15.0;
const FOLDED: f64 = 0.7;
/// How fast a driver goes on whose car has braked against its trailer's swing, a share of the speed before.
const EASED: f64 = 0.8;
/// How long a driver takes to look in the mirror and see that the trailer has gone, s.
const REACTS: f64 = 4.0;
/// How hard a car with something behind it then stops, m/s² of its own weight.
const STOPS: f64 = 5.0;
/// The bend an articulated truck brakes on, m: where one that breaks away can go; and the angle past which it has folded, rad.
const BEND: f64 = 400.0;
const JACKED: f64 = 1.0;
/// How far ahead of its rear axle an articulated truck's kingpin stands, m.
const KINGPIN: f64 = 0.6;
/// A walk, m/s, and the circle its centre takes round Directive 96/53/EC's of 12.5 m: that brings its outer front corner to 12.5.
const WALK: f64 = 2.5;
const NARROW: f64 = 10.23;
/// A drive through town, m/s.
const TOWN: f64 = 50.0 / 3.6;
/// A held speed's pull, N a kg for each m/s off it.
const HOLD: f64 = 1.5;
/// A body leaning this far has rolled over, rad.
const OVER: f64 = 0.8;
/// The park's slope, rad.
const SLOPE: f64 = 20.0 * core::f64::consts::PI / 180.0;
/// A hard start is timed to this speed, m/s, and the beat of its rear tyres' load read over this long, s.
const QUICK: f64 = 30.0 / 3.6;
const BEAT: f64 = 0.5;
/// The speed onto the ferry, m/s, and how hard its driver stops on it, m/s².
const ABOARD: (f64, f64) = (2.5, 1.0);

/// The frost, °C, and the speed a vehicle stops from in it.
const FROST: f64 = -10.0;
const TOWN_SPEED: MetersPerSecond = MetersPerSecond::new(TOWN);

/// A test.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Test {
    /// ISO 3888-2's lane change, entered at so many m/s.
    LaneChange(f64),
    /// ISO 4138's circle.
    #[default]
    Skidpad,
    /// A full stop.
    Brake {
        /// From 80 km/h on a wet road, or from 100 on a dry one.
        wet: bool,
        /// On treads at the legal limit, or new ones.
        worn: bool,
        /// With ABS, or its wheels left to lock.
        abs: bool,
    },
    /// A full stop, ABS working, from any speed on any film.
    Stop(Stop),
    /// A full stop in a frost of −10 °C from 50 km/h, ABS working.
    Frost(Frost),
    /// Standing braked on 20°.
    Park,
    /// Over a ramp onto a pontoon afloat, to stop on it.
    Ferry,
    /// Driven straight on with a front wheel's nuts only run up by hand.
    Loose,
    /// Held at a speed with something on its ball, which a gust sets swinging, then braked to a stop. For the cars, not the trucks.
    Tow {
        /// The speed, m/s.
        speed: f64,
        /// What is towed.
        towed: Towed,
        /// What is there against its snaking.
        aid: Aid,
        /// How it was coupled up: over speed bumps where it is not latched, and with no gust.
        latch: Latch,
    },
    /// Over speed bumps with a front spring rusted through its coat, until it breaks.
    Rusty,
    /// Straight on at a speed into a kerb with the left wheels.
    Kerb {
        /// The speed, m/s.
        speed: f64,
        /// Which.
        struck: Struck,
    },
    /// Straight on at a speed with a front tyre cut.
    Flat {
        /// The speed, m/s.
        speed: f64,
        /// Whether its tyres run flat.
        run_flat: bool,
    },
    /// From a stand at full throttle, its clutch dropped, on a dry road or a wet one.
    Launch {
        /// Whether it is wet.
        wet: bool,
    },
    /// An articulated truck's full stop from 80 km/h on a wet bend of 400 m, its wheel held where it was and one axle's anti-lock out, or
    /// none.
    Fold(Option<Axle>),
    /// An articulated truck's run from 80 km/h with one of its trailer's air lines torn: its foot off the pedal where that is the supply, else hard
    /// down.
    Lines(Hoses),
    /// An articulated truck at a walk round a circle of 12.5 m to its outer front corner.
    Turn,
    /// Driven by hand.
    Free,
}

/// Which of an articulated truck's axles lock.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axle {
    /// The tractor's front axle.
    Steer,
    /// The tractor's rear axle.
    Drive,
    /// The trailer's three.
    Trailer,
}

/// A frosty road and what the vehicle is shod with.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Frost {
    /// Whether packed snow lies on it.
    pub snow: bool,
    /// What its tyres are made for.
    pub season: Season,
}

/// A stop's start and its road.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stop {
    /// The speed the brakes go on at.
    pub from: MetersPerSecond,
    /// The water over the road's texture.
    pub water: Meters,
    /// The ice in it.
    pub ice: Meters,
    /// On treads at the legal limit, or new ones.
    pub worn: bool,
    /// The frost it is in, if it is.
    pub frost: Option<Frost>,
}

impl Test {
    /// The speed bumps on its road.
    fn bumps(self) -> Option<Bumps> {
        match self {
            Self::Rusty => Some(rusty::LOW),
            Self::Tow { latch: Latch::Open | Latch::Bare, .. } => Some(rusty::HUMPS),
            _ => None,
        }
    }

    /// The stop this test is, if it is one.
    fn stop(self) -> Option<Stop> {
        match self {
            Self::Brake { wet, worn, .. } => Some(Stop {
                from: MetersPerSecond::new(if wet { 80.0 } else { 100.0 } / 3.6),
                water: if wet { WATER } else { Meters::new(0.0) },
                ice: Meters::new(0.0),
                worn,
                frost: None,
            }),
            Self::Frost(frost) => Some(Stop {
                from: TOWN_SPEED,
                water: Meters::new(0.0),
                ice: Meters::new(0.0),
                worn: false,
                frost: Some(frost),
            }),
            Self::Stop(stop) => Some(stop),
            Self::Fold(_) => {
                let (from, ice) = (MetersPerSecond::new(80.0 / 3.6), Meters::new(0.0));
                Some(Stop { from, water: WATER, ice, worn: false, frost: None })
            }
            Self::Lines(_) => {
                let (from, dry) = (MetersPerSecond::new(80.0 / 3.6), Meters::new(0.0));
                Some(Stop { from, water: dry, ice: dry, worn: false, frost: None })
            }
            Self::LaneChange(_)
            | Self::Skidpad
            | Self::Park
            | Self::Ferry
            | Self::Loose
            | Self::Rusty
            | Self::Kerb { .. }
            | Self::Flat { .. }
            | Self::Launch { .. }
            | Self::Tow { .. }
            | Self::Turn
            | Self::Free => None,
        }
    }
}

/// What the keys ask of the driver's hands and feet in free driving ([`kn_suspension::hands`]): the pedals 0 to 1, and the wheel −1
/// (right) to 1 (left) of its lock.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Hands {
    /// The wheel: 0 lets go of it.
    pub wheel: f64,
    /// The throttle.
    pub throttle: f64,
    /// The brake.
    pub brake: f64,
    /// Whether the throttle drives it backward.
    pub back: bool,
}

/// What a vehicle shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// Seconds since its test began, nothing while it settles.
    pub time: f64,
    /// Its speed, m/s.
    pub speed: f64,
    /// The front wheels' steer as the steering wheel stands, rad to the left.
    pub steer: f64,
    /// What the driver feels at it, N·m to the left.
    pub torque: f64,
    /// Its side acceleration, g, to the left.
    pub lateral: f64,
    /// The most so far, whichever way.
    pub most: f64,
    /// Its yaw rate, rad/s to the left.
    pub yaw: f64,
    /// The angle between its heading and its centre's path, rad.
    pub slide: f64,
    /// Its body's lean, rad, positive to the right.
    pub roll: f64,
    /// Each tyre's load, N.
    pub loads: [f64; 4],
    /// Each wheel's slip ratio along its own path, braking positive.
    pub slips: [f64; 4],
    /// The cones struck.
    pub cones: usize,
    /// How far it is off its line, m.
    pub off: f64,
    /// How far it has come along its test, m; on the slope, how far it has crept, m.
    pub distance: f64,
    /// The understeer gradient, degrees a g, once the circle's straight part has been driven.
    pub gradient: Option<f64>,
    /// The ferry's pontoon: how far down it stands, m, how far it is pitched, its far end down, rad, and how far off its
    /// moorings it is, m.
    pub afloat: Option<[f64; 3]>,
    /// An articulated truck's circle: the outermost and the innermost its sides have come from its centre in the last quarter of a round, m.
    pub swept: Option<[f64; 2]>,
    /// What it tows.
    pub pulled: Option<Pulled>,
    /// The front right wheel's nuts, where they were left loose.
    pub nuts: Option<Nuts>,
    /// The front springs, where the left one is rusted.
    pub springs: Option<Springs>,
    /// What the kerb has done.
    pub bent: Option<Bent>,
    /// The tyre that was cut.
    pub flat: Option<Flat>,
    /// What a hard start does.
    pub start: Option<Start>,
    /// A rear axle on air: its left and its right spring's gauge pressure, Pa, and height, m, and the main reservoir's pressure.
    pub air: Option<([[f64; 2]; 2], f64)>,
    /// Whether its test is over.
    pub over: bool,
}

/// A vehicle at its test.
pub struct Cars {
    kind: Kind,
    test: Test,
    pub(super) car: Car,
    ferry: Option<Ferry>,
    nuts: Option<Loose>,
    kerb: Option<Kerb>,
    holed: Option<Holed>,
    engine: Option<Engine>,
    /// The rear tyres' least and most load over the half second under way, N, and how long that has been.
    swing: [f64; 3],
    swings: Swings,
    /// How long its trailer has been off its ball, s.
    adrift: f64,
    /// A car's watch for a trailer that swings.
    watch: Watch,
    clock: f64,
    steer: f64,
    channels: [Channel; 4],
    /// The share of a full pedal the brakes have come to.
    filled: f64,
    learnt: Bicycle,
    lanes: [Lane; 3],
    struck: Vec<usize>,
    /// The driver's hands in free driving.
    pub hands: Hands,
    /// Their feet on the throttle and the brake.
    feet: [Foot; 2],
    start: DVec3,
    /// The circle's sums for its gradient's line: count, a, δ, a², aδ.
    sums: [f64; 5],
    ended: Option<f64>,
    reading: Reading,
}

impl Cars {
    /// `kind` set to begin `test`. `None` if it cannot be built.
    #[must_use]
    pub fn new(kind: Kind, test: Test) -> Option<Self> {
        let speed = match test {
            Test::LaneChange(v) => v,
            Test::Skidpad => PAD.0,
            Test::Brake { .. } | Test::Stop(_) | Test::Frost(_) | Test::Fold(_) | Test::Lines(_) => {
                test.stop().map_or(0.0, |s| s.from.value())
            }
            Test::Turn => WALK,
            Test::Ferry => ABOARD.0,
            Test::Loose | Test::Rusty => TOWN,
            Test::Tow { speed, .. } | Test::Flat { speed, .. } | Test::Kerb { speed, .. } => speed,
            Test::Park | Test::Launch { .. } | Test::Free => 0.0,
        };
        let run_flat = matches!(test, Test::Flat { run_flat: true, .. });
        let design = Design { run_flat, arms: matches!(test, Test::Kerb { .. }), ..kind.design() };
        let aboard = test == Test::Ferry;
        let slope = if test == Test::Park { SLOPE } else { 0.0 };
        let road = (DQuat::from_rotation_z(slope), aboard.then_some(EDGE));
        let mut car = Car::new(design, road, speed)?;
        let ferry = if aboard { Some(Ferry::new(&mut car.world)?) } else { None };
        let nuts = if test == Test::Loose { Some(Loose::new(&car)?) } else { None };
        let kerb = if let Test::Kerb { struck, .. } = test { Some(Kerb::new(&mut car, struck)?) } else { None };
        if test == Test::Rusty {
            rusty::fit(&mut car);
        }
        let holed = matches!(test, Test::Flat { .. }).then(|| Holed::new(&mut car));
        if let Test::Tow { speed, towed, aid, latch } = test
            && !kind.folds()
            && !car.hitch((towed, aid, latch), speed)
        {
            return None;
        }
        let carries = if kind == Kind::Tanker { Carries::Milk } else { Carries::Goods };
        if kind.folds() && !car.couple((carries, KINGPIN), (road.0, speed)) {
            return None;
        }
        let learnt = car.learnt();
        Some(Self {
            kind,
            test,
            start: car.pose().position,
            car,
            ferry,
            nuts,
            kerb,
            holed,
            engine: matches!(test, Test::Launch { .. }).then(Engine::default),
            swing: [f64::INFINITY, 0.0, 0.0],
            swings: Swings::default(),
            watch: Watch::default(),
            adrift: 0.0,
            clock: 0.0,
            steer: 0.0,
            channels: [Channel(1.0); 4],
            filled: 0.0,
            learnt,
            lanes: lanes(design.size[2], kind.truck()),
            struck: Vec::new(),
            hands: Hands::default(),
            feet: [Foot::default(); 2],
            sums: [0.0; 5],
            ended: None,
            reading: Reading::default(),
        })
    }

    /// The vehicle and its test.
    #[must_use]
    pub const fn setting(&self) -> (Kind, Test) {
        (self.kind, self.test)
    }

    /// How far along `x` its test begins, m: a vehicle rolls up to its lanes, or to where its brakes go on, while it
    /// settles.
    #[must_use]
    pub fn run_up(&self) -> f64 {
        match self.test {
            Test::LaneChange(v) => v * SETTLE,
            Test::Brake { .. } | Test::Stop(_) | Test::Frost(_) | Test::Fold(_) | Test::Lines(_) => {
                self.test.stop().map_or(0.0, |s| s.from.value() * SETTLE)
            }
            _ => 0.0,
        }
    }

    /// How long after it is set down on a slope a vehicle stands where it is to stay, s: it rocks on its springs, and on air its
    /// valves level it.
    #[must_use]
    pub fn stands_after(&self) -> f64 {
        if self.car.air.is_some() { LEVELS } else { 2.0 * SETTLE + AFTER }
    }

    /// One 240 Hz step. True once its test has been over long enough to be started again.
    pub fn step(&mut self) -> bool {
        let dt = self.car.world.settings().step.value();
        let begun = self.clock >= SETTLE;
        self.clock += dt;
        let stood = self.test == Test::Park && self.clock < self.stands_after();
        if (self.clock >= SETTLE && !begun) || stood {
            self.start = self.car.pose().position;
        }
        let (pose, [v, _]) = (self.car.pose(), self.car.motion());
        let speed = v.dot(pose.rotation * DVec3::X);
        self.steer(&pose, speed, dt);
        self.pedals(speed, begun, dt);
        if begun && let (Test::Tow { towed, latch: Latch::Shut, .. }, Some(t)) = (self.test, &self.car.towed) {
            let (share, blows) = GUST;
            if self.clock - SETTLE < blows
                && let Some(at) = self.car.world.pose(t.body)
            {
                let [mass, ..] = towed.weighs();
                self.car.world.apply_force(t.body, DVec3::Z * (share * mass * G), at.position);
            }
        }
        let wetted =
            Stop { from: MetersPerSecond::new(0.0), water: WATER, ice: Meters::new(0.0), worn: false, frost: None };
        let stop = self.test.stop().or((self.test == Test::Launch { wet: true }).then_some(wetted));
        let slope = if self.test == Test::Park { SLOPE } else { 0.0 };
        let laid = self.ferry.as_ref().map_or_else(Laid::default, |f| f.decks.look(&self.car.world));
        let edge = self.ferry.as_ref().map(|_| EDGE);
        let bumps = self.test.bumps();
        if let Some(kerb) = &self.kerb {
            kerb.prepare(&mut self.car);
        }
        let _ = self.car.step(|t| {
            let road = Bumpy { plane: road(t, stop, speed, slope), bumps };
            laid.over(Quay { road, edge }, Shoe::Rubber)
        });
        if begun && let Some(engine) = self.engine.as_mut() {
            engine.finish(&self.car, dt);
        }
        if let Some(nuts) = self.nuts.as_mut() {
            nuts.step(&mut self.car);
        }
        if begun && let Some(holed) = self.holed.as_mut() {
            holed.step(&mut self.car, self.clock - SETTLE);
        }
        self.read(begun, dt);
        self.ended.is_some_and(|at| self.clock - at > AFTER)
    }

    /// Turns the wheel: a driver's towards the line of the test, or the hands' that hold it, a key's or none.
    fn steer(&mut self, pose: &Pose, speed: f64, dt: f64) {
        let asked = match self.test {
            Test::Free => {
                let key = self.hands.wheel;
                self.car.steered.ask =
                    if key == 0.0 { Ask::Loose } else { Ask::Hold(self.car.steered.lock() * key.clamp(-1.0, 1.0)) };
                self.car.steered.calm = None;
                return;
            }
            // It is held straight: what the trailer does is its own.
            Test::Park | Test::Tow { .. } | Test::Launch { .. } => 0.0,
            Test::Fold(_) => self.car.design.wheelbase / BEND,
            Test::Turn => self.round(pose),
            Test::LaneChange(_)
            | Test::Skidpad
            | Test::Brake { .. }
            | Test::Stop(_)
            | Test::Lines(_)
            | Test::Frost(_)
            | Test::Ferry
            | Test::Loose
            | Test::Rusty
            | Test::Flat { .. }
            | Test::Kerb { .. } => self.preview(pose, speed),
        };
        self.steer = turned(self.steer, asked, dt);
        // A driver who knows the course is as quick at speed as parked.
        self.car.steered.calm = Some(MetersPerSecond::new(0.0));
        self.car.steered.ask = Ask::Hold(self.car.steered.wheel(self.steer));
    }

    /// The steer that keeps it on its narrow circle at a walk: what the circle asks of its wheelbase, more where it is outside it or its nose
    /// points out of it.
    fn round(&self, pose: &Pose) -> f64 {
        let [_, front] = self.car.design.loaded();
        let long = self.car.design.wheelbase;
        // Its centre goes round outside its rear axle, whose own circle is smaller.
        let behind = front * long;
        let rear = libm::sqrt(NARROW * NARROW - behind * behind);
        let out = pose.position + DVec3::new(0.0, 0.0, NARROW);
        let far = libm::hypot(out.x, out.z);
        let nose = (pose.rotation * DVec3::X).dot(DVec3::new(out.x, 0.0, out.z)) / far - behind / far;
        libm::atan(long / rear) + 0.3 * (far - NARROW) + nose
    }

    /// The steer that follows the test's line.
    fn preview(&self, pose: &Pose, speed: f64) -> f64 {
        let (ahead, left) = (pose.rotation * DVec3::X, pose.rotation * -DVec3::Z);
        let [v, w] = self.car.motion();
        let at = pose.position;
        let width = (self.car.design.size[2], self.kind.truck());
        // The line's point about `d` on, seen from the vehicle: how far to its left.
        let line = |d: f64| {
            let to = match self.test {
                Test::Skidpad => {
                    // The circle's centre is a radius to the start's left.
                    let centre = DVec3::new(0.0, 0.0, -RADIUS);
                    let out = at - centre;
                    let round = libm::atan2(-out.z, out.x) + d / RADIUS;
                    centre + DVec3::new(libm::cos(round), 0.0, -libm::sin(round)) * RADIUS
                }
                Test::LaneChange(_) => {
                    let x = at.x + d * ahead.x;
                    DVec3::new(x, 0.0, line(&self.lanes, width, x - self.run_up()))
                }
                _ => DVec3::new(at.x + d * ahead.x, 0.0, 0.0),
            };
            (to - at).dot(left)
        };
        self.learnt.preview(speed, [v.dot(left), w.dot(DVec3::Y)], line)
    }

    /// Works the pedals.
    fn pedals(&mut self, speed: f64, begun: bool, dt: f64) {
        let mass = self.car.design.mass + if self.car.semi.is_some() { semi::MASS } else { 0.0 };
        let [made_for, _] = self.car.design.loaded();
        let hold = |asked: f64| HOLD * mass * (asked - speed);
        let (push, brake) = match self.test {
            Test::LaneChange(v) => (if begun { 0.0 } else { hold(v) }, 0.0),
            Test::Skidpad if self.ended.is_some() => (0.0, 0.0),
            Test::Skidpad => (hold(PAD.0 + PAD.1 * (self.clock - SETTLE).max(0.0)), 0.0),
            Test::Turn => (hold(WALK), 0.0),
            Test::Brake { .. } | Test::Stop(_) | Test::Frost(_) | Test::Fold(_) | Test::Lines(_) if !begun => {
                (hold(self.test.stop().map_or(0.0, |s| s.from.value())), 0.0)
            }
            // The driver sees that it is gone, and stops.
            Test::Tow { .. } if self.adrift > REACTS => (0.0, STOPS / (STRONG * G)),
            Test::Tow { speed, .. } if self.clock - SETTLE < SWINGS && self.ended.is_none() => {
                // Once the car has had to brake against its trailer, its driver goes on slower.
                (hold(if self.watch.warned { EASED * speed } else { speed }), 0.0)
            }
            // Then the driver stops, unless it has folded up.
            Test::Tow { .. } => (0.0, if self.ended.is_some() { 0.0 } else { STOPS / (STRONG * G) }),
            // The driver lifts off once the wheel has gone.
            Test::Loose => (if self.reading.nuts.is_some_and(|n| n.off) { 0.0 } else { hold(TOWN) }, 0.0),
            // And brakes gently once the spring has.
            Test::Rusty if self.reading.springs.is_some_and(|s| s.broken > 0) => (0.0, 0.2),
            Test::Rusty => (hold(TOWN), 0.0),
            Test::Kerb { speed: v, .. } => {
                let x = self.car.pose().position.x;
                match self.kerb.as_ref().and_then(|k| k.holds(x, v)) {
                    Some(v) => (hold(v), if speed > v + 1.0 { 0.4 } else { 0.0 }),
                    None => (0.0, 0.3),
                }
            }
            // The driver goes on until it comes apart, and then stops.
            Test::Flat { speed: v, .. } if self.holed.is_none_or(|h| h.goes(self.clock - SETTLE)) => (hold(v), 0.0),
            Test::Flat { .. } => (0.0, 0.3),
            Test::Ferry => {
                let left = self.ferry.as_ref().map_or(0.0, Ferry::stop) - self.car.pose().position.x;
                let (cruise, slowing) = ABOARD;
                if left > 0.5 * cruise * cruise / slowing {
                    (hold(cruise), 0.0)
                } else {
                    (0.0, slowing * mass / (STRONG * G * made_for))
                }
            }
            // The engine turns the wheels by its own shafts once the clutch is in; before that and at the end its brakes are on.
            Test::Launch { .. } => (0.0, if begun && self.ended.is_none() { 0.0 } else { 1.0 }),
            Test::Lines(Hoses::Supply) => (0.0, 0.0),
            Test::Brake { .. } | Test::Stop(_) | Test::Frost(_) | Test::Fold(_) | Test::Lines(_) | Test::Park => {
                (0.0, 1.0)
            }
            Test::Free => {
                let way = if self.hands.back { -0.3 } else { 1.0 };
                for (foot, asked) in self.feet.iter_mut().zip([self.hands.throttle, self.hands.brake]) {
                    foot.press(asked, Seconds::new(dt));
                }
                let [Foot(throttle), Foot(brake)] = self.feet;
                (throttle * way * mass * G, brake)
            }
        };
        let asks = self.calms(speed, dt);
        let (push, brake) = if asks.cut { (0.0, brake.max(asks.all)) } else { (push, brake) };
        let filling = self.car.design.filling;
        let pedal = brake;
        self.filled += (brake - self.filled) * if filling > 0.0 { -libm::expm1(-dt / filling) } else { 1.0 };
        let brake = self.filled;
        if let Some(towed) = &mut self.car.towed {
            towed.lit = brake > 0.01;
        }
        let power = self.car.design.power / speed.abs().max(1.0);
        // No more than its engine gives, and no more than half its weight.
        let push = push.clamp(-power, power).clamp(-0.5 * mass * G, 0.5 * mass * G);
        let radius = self.car.corners.get(2).map_or(0.3, |c| c.tyre.size().free.value());
        match &self.engine {
            Some(engine) if begun && self.ended.is_none() => engine.prepare(&mut self.car, dt),
            _ => self.car.drive(push * radius),
        }
        let abs = !matches!(self.test, Test::Brake { abs: false, .. } | Test::Park);
        let works = |axle: Axle| abs && self.test != Test::Fold(Some(axle));
        let dead = [Axle::Steer, Axle::Drive].map(|axle| !works(axle));
        if let Some(semi) = &mut self.car.semi {
            if let (Test::Lines(hoses), true) = (self.test, begun) {
                semi.lines.tear(hoses);
            }
            semi.brake(&self.car.world, (pedal, filling), (works(Axle::Trailer), speed), dt);
        }
        let track = self.car.design.track;
        for n in 0..self.car.corners.len() {
            let rim = self.car.rim(n);
            let front = self.car.design.brakes;
            let share = if n < 2 { front } else { 1.0 - front };
            let share = share * self.car.eased(n);
            let (Some(c), Some(channel)) = (self.car.corners.get_mut(n), self.channels.get_mut(n)) else { continue };
            let full = STRONG * 0.5 * share * made_for * G * c.tyre.size().free.value();
            let abs = !dead.get(n / 2).copied().unwrap_or(false);
            // Its controller brakes the left wheels to turn it left, by the arm of half its track.
            let side = asks.yaw * if n % 2 == 0 { 1.0 } else { -1.0 };
            let against = side.max(0.0) * share * 2.0 / track * c.tyre.size().free.value();
            let pass =
                if abs && brake + against > 0.0 { channel.pass((n < 2, filling), [rim, speed], dt) } else { 1.0 };
            c.tyre.set_brake(NewtonMeters::new((full * brake + against) * pass));
        }
    }

    /// What its controller asks against a swinging trailer, where it has one.
    fn calms(&mut self, speed: f64, dt: f64) -> Asks {
        if !matches!(self.test, Test::Tow { aid: Aid::Car, .. }) || self.ended.is_some() {
            return Asks::default();
        }
        let [_, turns] = self.car.motion();
        self.watch.car(turns.y, speed, dt)
    }

    /// Reads the vehicle after its step.
    fn read(&mut self, begun: bool, dt: f64) {
        let (pose, [v, w]) = (self.car.pose(), self.car.motion());
        let ahead = pose.rotation * DVec3::X;
        let left = pose.rotation * -DVec3::Z;
        let speed = v.length();
        let yaw = w.dot(DVec3::Y);
        let mut sides = [0.0; 4];
        for (side, c) in sides.iter_mut().zip(&self.car.corners) {
            *side = across(&c.tyre, &self.car.world, left);
        }
        let force: f64 = sides.iter().sum();
        // An articulated truck's tractor carries the kingpin's load round too.
        let carries = if self.car.semi.is_some() { self.car.design.loaded()[0] } else { self.car.design.mass };
        let lateral = force / (carries * G);
        let r = &mut self.reading;
        r.time = (self.clock - SETTLE).max(0.0);
        r.speed = speed;
        let felt = self.car.steered.steering.felt;
        r.steer = self.car.steered.steers(felt.angle);
        r.torque = felt.torque;
        r.lateral += (lateral - r.lateral) * (dt / 0.1);
        if begun {
            r.most = r.most.max(r.lateral.abs());
        }
        r.yaw = yaw;
        r.slide = if speed > 1.0 { libm::atan2(v.dot(left), v.dot(ahead)) } else { 0.0 };
        r.roll = -libm::asin((pose.rotation * DVec3::Z).y.clamp(-1.0, 1.0));
        for (n, c) in self.car.corners.iter().enumerate() {
            if let (Some(load), Some(slip)) = (r.loads.get_mut(n), r.slips.get_mut(n)) {
                *load = c.tyre.load().value();
                let goes = self.car.along(n);
                *slip = if goes > 1.0 { 1.0 - self.car.rim(n) / goes } else { 0.0 };
            }
        }
        r.pulled = self.car.towed.as_ref().map(|t| t.reading(&self.car.world));
        if let Some(semi) = &self.car.semi {
            r.pulled = Some(semi.reading(&self.car.world));
        }
        if let Some(p) = r.pulled.as_mut() {
            self.adrift += if p.adrift.is_some() { dt } else { 0.0 };
            if r.time > GUST.1 && r.time < SWINGS && self.ended.is_none() {
                self.swings.add(p.angle, p.rate);
            }
            p.damping = self.swings.damping();
            p.wide = self.swings.wide();
            p.calmed |= self.watch.on.is_some();
        }
        if self.engine.is_some() && begun && self.ended.is_none() {
            self.start_reads(speed, dt);
        }
        let r = &mut self.reading;
        if let Some(kerb) = self.kerb.as_mut() {
            // Once it is slowing, what it reads is its stop's.
            if speed > 1.0 {
                kerb.read(&self.car, [sides[0], sides[1]], dt);
            }
            r.bent = Some(kerb.done);
        }
        r.flat = self.holed.map(|h| h.done);
        r.nuts = self.nuts.as_ref().map(Loose::reading);
        r.springs = if self.test == Test::Rusty { rusty::reading(&self.car) } else { None };
        r.air = self.car.air.as_ref().map(|air| {
            let mut bags = air.bags(&self.car.world).map(|(bar, height)| [bar.value(), height.value()]);
            ([(); 2].map(|()| bags.next().unwrap_or_default()), air.main().value())
        });
        r.afloat = self.ferry.as_ref().map(|f| f.sits(&self.car.world));
        if begun && self.ended.is_none() {
            self.follow(&pose, speed);
        }
    }

    /// Reads a hard start: the axle's nose, the beat of the rear tyres' load, and the time it takes.
    fn start_reads(&mut self, speed: f64, dt: f64) {
        let mut s = self.reading.start.unwrap_or_default();
        let wound = self.car.live.map_or(0.0, |l| l.wound(&self.car.world, self.car.body));
        s.wound = [wound, s.wound[1].max(wound.abs())];
        let [_, _, left, right] = self.reading.loads;
        let [least, most, lasted] = &mut self.swing;
        (*least, *most, *lasted) = (least.min(left.min(right)), most.max(left.max(right)), *lasted + dt);
        if *lasted >= BEAT {
            let half = 0.5 * (*most - *least);
            s.beats = [half, s.beats[1].max(half)];
            self.swing = [f64::INFINITY, 0.0, 0.0];
        }
        if left.min(right) <= 0.0 {
            s.light += dt;
        }
        if s.took.is_none() && speed > QUICK {
            s.took = Some(self.reading.time);
        }
        self.reading.start = Some(s);
    }

    /// Follows the test: how far, how near its line, and whether it is over.
    fn follow(&mut self, pose: &Pose, speed: f64) {
        let gone = pose.position - self.start;
        let over = match self.test {
            Test::LaneChange(_) => {
                self.cones(pose);
                let x = pose.position.x - self.run_up();
                self.reading.off = pose.position.z - line(&self.lanes, (self.car.design.size[2], self.kind.truck()), x);
                self.reading.distance = x;
                self.lanes.last().is_some_and(|l| x > l.along[1] + self.car.design.size[0])
            }
            Test::Skidpad => {
                let out = pose.position - DVec3::new(0.0, 0.0, -RADIUS);
                self.reading.off = libm::hypot(out.x, out.z) - RADIUS;
                self.reading.distance += speed * self.car.world.settings().step.value();
                self.gradient(speed);
                // One whose inner wheel lifts first drives no faster.
                // An articulated truck stops gaining long before: it lifts the wheel that drives it.
                let long = if self.kind.folds() { 50.0 } else { 85.0 };
                (self.reading.off.abs() > PAD.2 && self.reading.time > 2.0) || self.reading.time > long
            }
            Test::Brake { .. } | Test::Stop(_) | Test::Lines(_) | Test::Frost(_) => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                speed < 0.05
            }
            Test::Ferry => {
                self.reading.distance = gone.x;
                self.reading.off = pose.position.z;
                speed < 0.05 && self.ferry.as_ref().is_some_and(|f| pose.position.x > f.stop() - 2.0)
            }
            Test::Loose => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                speed < 0.2 && self.reading.nuts.is_some_and(|n| n.off)
            }
            Test::Rusty => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                speed < 0.05 && self.reading.springs.is_some_and(|s| s.broken > 0)
            }
            Test::Launch { .. } => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                self.reading.start.is_some_and(|s| s.took.is_some())
            }
            Test::Kerb { .. } | Test::Flat { .. } => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                speed < 0.05
            }
            Test::Park => {
                self.reading.distance = gone.length();
                false
            }
            Test::Fold(_) => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                speed.abs() < 0.05 || self.reading.pulled.is_some_and(|p| p.angle.abs() > JACKED)
            }
            Test::Turn => self.sweep(speed),
            Test::Tow { .. } => {
                self.reading.distance = gone.length();
                self.reading.off = pose.position.z;
                match self.reading.pulled.and_then(|p| p.adrift) {
                    Some(a) => speed < 0.05 && a.speed < 0.05,
                    None => speed < 0.05 || self.reading.pulled.is_some_and(|p| p.angle.abs() > FOLDED),
                }
            }
            Test::Free => {
                self.reading.distance = gone.length();
                false
            }
        };
        let over = over || self.reading.roll.abs() > OVER;
        if over {
            self.ended = Some(self.clock);
        }
        self.reading.over = over;
    }

    /// Takes how far out and in its sides are on its circle, over a quarter of a round after its first. True once that is done.
    fn sweep(&mut self, speed: f64) -> bool {
        self.reading.distance += speed * self.car.world.settings().step.value();
        let rounds = self.reading.distance / (2.0 * core::f64::consts::PI * NARROW);
        let middle = DVec3::new(0.0, 0.0, -NARROW);
        if rounds > 1.0
            && let Some(semi) = &self.car.semi
        {
            let inner = semi.clears(&self.car.world, middle);
            let outer = self.car.reaches(middle);
            let [out, inside] = self.reading.swept.unwrap_or([outer, inner]);
            self.reading.swept = Some([out.max(outer), inside.min(inner)]);
        }
        rounds > 1.25
    }

    /// Adds this step to the circle's line of steer beyond Ackermann against side acceleration, and reads its slope.
    fn gradient(&mut self, speed: f64) {
        let d = self.car.design;
        let r = &mut self.reading;
        let a = r.yaw * speed / G;
        let extra = r.steer - if speed > 0.1 { d.wheelbase * r.yaw / speed } else { 0.0 };
        if (LINEAR[0]..LINEAR[1]).contains(&a) {
            for (sum, add) in self.sums.iter_mut().zip([1.0, a, extra, a * a, a * extra]) {
                *sum += add;
            }
        } else if a >= LINEAR[1] && r.gradient.is_none() {
            let [n, x, y, xx, xy] = self.sums;
            let spread = n * xx - x * x;
            if spread > 0.0 {
                r.gradient = Some(((n * xy - x * y) / spread).to_degrees());
            }
        }
    }

    /// Counts the cones the body's sides have crossed.
    fn cones(&mut self, pose: &Pose) {
        let [l, _, w] = self.car.design.size;
        let up = self.run_up();
        let middle = DVec3::new(-(self.car.design.front - 0.5) * self.car.design.wheelbase, 0.0, 0.0);
        let mut n = 0;
        for lane in &self.lanes {
            for [x, z] in lane.cones() {
                // The cone in the body's own frame.
                let at = pose.rotation.inverse() * (DVec3::new(x + up, pose.position.y, z) - pose.position) - middle;
                if at.x.abs() < 0.5 * l && at.z.abs() < 0.5 * w && !self.struck.contains(&n) {
                    self.struck.push(n);
                }
                n += 1;
            }
        }
        // A corner that has gone round the end of a row and is outside its lane has taken it too.
        for x in [-0.5, 0.5] {
            for z in [-0.5, 0.5] {
                let corner = pose.position + pose.rotation * (middle + DVec3::new(x * l, 0.0, z * w));
                let at = [corner.x - up, corner.z];
                if self.lanes.iter().any(|lane| lane.outside(at)) && self.struck.is_empty() {
                    self.struck.push(usize::MAX);
                }
            }
        }
        self.reading.cones = self.struck.len();
    }

    /// What it shows.
    #[must_use]
    pub const fn reading(&self) -> &Reading {
        &self.reading
    }

    /// The road's slab and its world, for what else is to stand in it.
    pub(in crate::traction::bench) const fn rig(&mut self) -> (BodyId, &mut World) {
        (self.car.road, &mut self.car.world)
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.car.world
    }

    /// Its wheels' bodies with each tyre's free radius and width, to draw them.
    #[must_use]
    pub fn wheels(&self) -> Vec<(BodyId, [f64; 2])> {
        let size = |t: &Tyre| [t.size().free.value(), t.size().width.value()];
        let towed = self.car.towed.iter().flat_map(Trailer::tyres);
        let towed = towed.chain(self.car.semi.iter().flat_map(Semi::tyres));
        self.car.corners.iter().map(|c| &c.tyre).chain(towed).map(|t| (t.wheel(), size(t))).collect()
    }

    /// The lane change's lanes and how far along `x` they are moved; nothing in another test.
    #[must_use]
    pub fn cones_at(&self) -> Option<([Lane; 3], f64)> {
        matches!(self.test, Test::LaneChange(_)).then(|| (self.lanes, self.run_up()))
    }

    /// The skidpad's radius, its centre that far to the start's left; nothing in another test.
    #[must_use]
    pub fn circle(&self) -> Option<f64> {
        (self.test == Test::Skidpad).then_some(RADIUS)
    }

    /// Where each speed bump begins along `x`, m, and their height, length and back's radius, m; none in another test.
    #[must_use]
    pub fn bumps(&self) -> Option<(Vec<f64>, [f64; 3])> {
        self.test.bumps().map(|b| (b.places().collect(), b.shape()))
    }

    /// The kerb's face from end to end, m, and how high it stands; none in another test.
    #[must_use]
    pub fn kerb(&self) -> Option<([DVec3; 2], f64)> {
        self.kerb.as_ref().map(Kerb::ends)
    }

    /// Where the road ends along `x`, m, at a quay; nothing in another test.
    #[must_use]
    pub fn edge(&self) -> Option<f64> {
        self.ferry.as_ref().map(|_| EDGE)
    }

    /// The road's slope, rad, rising toward `+x`.
    #[must_use]
    pub fn slope(&self) -> f64 {
        if self.test == Test::Park { SLOPE } else { 0.0 }
    }

    /// Where it is.
    #[must_use]
    pub fn at(&self) -> DVec3 {
        self.car.pose().position
    }
}

/// The road's side force on a tyre, along `left`, N.
fn across(tyre: &Tyre, world: &World, left: DVec3) -> f64 {
    let Some(pose) = world.pose(tyre.wheel()) else { return 0.0 };
    // The wheel's axle is its own z; ahead is up × axle, and its rows run along ahead and across `ahead × up`.
    let axle = pose.rotation * DVec3::Z;
    let ahead = DVec3::Y.cross(axle).try_normalize().unwrap_or(DVec3::X);
    let [fx, fy] = tyre.force().map(|f| f.value());
    (ahead * fx + ahead.cross(DVec3::Y) * fy).dot(left)
}

/// What a tyre made for its season keeps of its grip on a frosty road, bare or under 20 mm of packed snow, its rubber no warmer than the air.
fn frosty(tyre: &Tyre, frost: Frost) -> f64 {
    let shod = Shod::new(frost.season, tyre.size().class.season());
    let snow = Meters::new(if frost.snow { 0.02 } else { 0.0 });
    let window = Kelvin::from_celsius(FROST).map_or(1.0, |t| frost.season.compound().0.grip(t));
    window * shod.road * road_grip(Meters::ZERO, Meters::ZERO, (snow, 0.0), Meters::ZERO, shod)
}

/// The road under a tyre at `speed`: dry asphalt, or a stop's, its water as the tread and the pressure leave it and its
/// ice in the reference road's texture.
fn road(tyre: &Tyre, stop: Option<Stop>, speed: f64, slope: f64) -> Plane {
    let mut plane = Plane::slope(Radians::new(slope));
    if let Some(stop) = stop {
        let size = tyre.size();
        let mut tread = Tread::new(size.tread_depth, 0.0);
        if stop.worn {
            tread.depth = LEGAL_DEPTH;
        }
        let gauge = Pascals::new(size.placard.value());
        plane.road.grip = wet::grip(&tread, stop.water, gauge, MetersPerSecond::new(speed))
            * match stop.frost {
                Some(frost) => frosty(tyre, frost),
                None => road_grip(stop.water, stop.ice, (Meters::ZERO, 0.0), Meters::ZERO, Shod::default()),
            };
    }
    plane
}
