//! The six tests run and read.

use kn_couple_traction::{Laid, Plane, Tread as Shoe, Tyre};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyId, World};
use kn_suspension::hands::Foot;
use kn_tyre::road::road_grip;
use kn_tyre::season::Shod;
use kn_tyre::thermal::{LEGAL_DEPTH, Tread};
use kn_tyre::wet;
use kn_units::{Kelvin, Meters, MetersPerSecond, Pascals, Radians};

use super::build::Car;
use super::course::{Lane, RADIUS, lanes};
use super::design::{Design, Kind};
use super::driver::{Bicycle, Channel};
use super::ferry::{EDGE, Ferry, Quay};
use super::holed::{Flat, Holed};
use super::kerb::{Bent, Kerb};
use super::live::{Engine, Start};
use super::nuts::{Loose, Nuts};
use super::rusty::{self, Bumpy, Springs};
use super::semi::{Carries, Semi};
use super::towed::{Latch, Pulled, Swings, Trailer, Watch};

mod drive;
mod read;
mod test;

pub use test::{Axle, Frost, Stop, Test};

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
