//! The run: the ground, the ramp of the loading car's pull and what is read off it.

use kn_math::DVec3;
use kn_physics::World;
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{GRAVITY, MacroMap, Strata, World as Ground};
use kn_units::Seconds;

use super::tractor::{MASS, Tractor};

/// The travel at no pull, m/s: 5 km/h, a ploughing speed and the slow end of the Nebraska tests'.
const SPEED: f64 = 5.0 / 3.6;
/// How long it takes to pull away, s, how long it runs with nothing behind it, and how fast the pull then grows,
/// tractor's weights a second.
const PULL_AWAY: f64 = 3.0;
const SETTLE: f64 = 7.0;
const RAMP: f64 = 0.02;
/// The slip that ends a run: past any tyre's best.
const SPUN: f64 = 0.3;
/// Where its rear axle starts, m along the field, and where the run ends.
const START: f64 = 4.0;
const END: f64 = 94.0;
/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// The averaging of what is read, s: the soil is met a cell at a time.
const SMOOTH: f64 = 0.5;

/// What the test is run on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Field {
    /// Concrete: rock bare at the surface, at the reference road's grip.
    #[default]
    Concrete,
    /// Firm loam that no wheel has pressed, 0.3 m of it on clay: C4's field before its traffic.
    Loam,
}

/// A point of the pull against slip.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Mark {
    /// The travel reduction (OECD Code 2): how much less it travels for each turn of its driving wheels than with
    /// nothing behind it.
    pub slip: f64,
    /// The drawbar pull over the tractor's weight.
    pub pull: f64,
}

/// What it shows after a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// The slip and the pull now, smoothed.
    pub now: Mark,
    /// Its speed, m/s.
    pub speed: f64,
    /// Each tyre's load, N, and how deep it stands in the ground, m: rear left, rear right, front left, front right.
    pub loads: [f64; 4],
    /// Each tyre's depth in the ground.
    pub sinkage: [f64; 4],
    /// The rear tyres' depth before the pull began, smoothed, m.
    pub rolled: f64,
    /// Whether it has spun out, or run off its field.
    pub over: bool,
}

/// The bench.
pub struct Drawbar {
    world: World,
    terrain: Terrain,
    tractor: Tractor,
    setting: (Field, f64),
    clock: f64,
    /// Its travel for each radian its rear wheels turn with nothing behind it, m, smoothed.
    free: f64,
    reading: Reading,
    marks: Vec<Mark>,
}

impl Drawbar {
    /// The tractor on `field`, its tyres at `bar`. `None` if it cannot be built.
    #[must_use]
    pub fn new(field: Field, bar: f64) -> Option<Self> {
        let layers: &[(SoilKind, i64)] = match field {
            Field::Concrete => &[],
            Field::Loam => &[(SoilKind::Loam, 3 * PER_METER / 10), (SoilKind::Clay, 3 * PER_METER)],
        };
        let terrain = Terrain::new(MacroMap::flat(0, Strata::new(layers)));
        let (world, tractor) = Tractor::new(START, bar)?;
        Some(Self {
            world,
            terrain,
            tractor,
            setting: (field, bar),
            clock: 0.0,
            free: 0.0,
            reading: Reading::default(),
            marks: Vec::new(),
        })
    }

    /// One 240 Hz step. True once its run is over.
    pub fn step(&mut self) -> bool {
        if self.reading.over {
            return true;
        }
        let dt = self.world.settings().step.value();
        self.clock += dt;
        let pull = RAMP * (self.clock - SETTLE).max(0.0) * MASS * GRAVITY;
        let _ = self.tractor.drive(&mut self.world, SPEED * (self.clock / PULL_AWAY).min(1.0), pull);
        for tyre in &mut self.tractor.tyres {
            let _ = tyre.prepare(&mut self.world, self.terrain.world());
        }
        self.world.step();
        let mut commits = Vec::new();
        for tyre in &mut self.tractor.tyres {
            tyre.finish(&self.world);
            commits.extend(tyre.commits(&self.world, self.terrain.world()));
        }
        let _ = self.terrain.step(commits, &Weather::default(), Seconds::new(dt));
        self.read(pull, dt);
        self.reading.over
    }

    /// Reads the tractor after its step.
    fn read(&mut self, pull: f64, dt: f64) {
        let Some((v, _)) = self.world.velocity(self.tractor.frame) else { return };
        let ease = dt / SMOOTH;
        let out = self.at().x > END;
        let r = &mut self.reading;
        r.speed = v.x;
        for (n, tyre) in self.tractor.tyres.iter().enumerate() {
            if let (Some(load), Some(deep)) = (r.loads.get_mut(n), r.sinkage.get_mut(n)) {
                *load = tyre.tyre().load().value();
                *deep = tyre.sinkage().value();
            }
        }
        let rear = 0.5 * (r.sinkage[0] + r.sinkage[1]);
        let travel = v.x / self.tractor.turning(&self.world).max(0.1);
        if pull <= 0.0 {
            self.free += (travel - self.free) * ease;
            r.rolled += (rear - r.rolled) * ease;
            return;
        }
        let slip = 1.0 - travel / self.free;
        r.now.slip += (slip - r.now.slip) * ease;
        r.now.pull += (pull / (MASS * GRAVITY) - r.now.pull) * ease;
        r.over = r.now.slip > SPUN || out;
        // A mark for each new half percent of slip: the curve as it is reached, never back over itself.
        if self.marks.last().is_none_or(|m| r.now.slip > m.slip + 0.005) {
            self.marks.push(r.now);
        }
    }

    /// The pull it holds at slip `slip`, over its weight, between the marks either side. `None` where the run has not
    /// come to it.
    #[must_use]
    pub fn pull_at(&self, slip: f64) -> Option<f64> {
        self.marks.windows(2).find_map(|w| {
            let [a, b] = w else { return None };
            let share = (slip - a.slip) / (b.slip - a.slip);
            (0.0..=1.0).contains(&share).then_some(a.pull + (b.pull - a.pull) * share)
        })
    }

    /// The marks so far, least slip first.
    #[must_use]
    pub fn marks(&self) -> &[Mark] {
        &self.marks
    }

    /// What it shows now.
    #[must_use]
    pub const fn reading(&self) -> &Reading {
        &self.reading
    }

    /// The field and the tyres' pressure, bar.
    #[must_use]
    pub const fn setting(&self) -> (Field, f64) {
        self.setting
    }

    /// Where the frame is.
    #[must_use]
    pub fn at(&self) -> DVec3 {
        self.world.pose(self.tractor.frame).map_or(DVec3::ZERO, |p| p.position)
    }

    /// Its bodies' world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The ground, to draw.
    #[must_use]
    pub fn ground(&self) -> &Ground {
        self.terrain.world()
    }

    /// The tractor's frame.
    #[must_use]
    pub const fn frame(&self) -> kn_physics::BodyId {
        self.tractor.frame
    }

    /// The wheels' bodies, the rear ones first, each with its tyre's free radius and width, m.
    #[must_use]
    pub fn wheels(&self) -> Vec<(kn_physics::BodyId, [f64; 2])> {
        let size = |t: &kn_couple_traction::Tyre| [t.size().free.value(), t.size().width.value()];
        self.tractor.tyres.iter().map(|t| (t.tyre().wheel(), size(t.tyre()))).collect()
    }
}
