//! The living town's streets: straight one-way carriageways across its 4 km, east and west on the ground, north and south
//! over bridges at every crossing, each a statistical route whose traffic leaves at one edge and comes in at the other.

use kn_lod_systems::{Archetype, Blows, Breach, Puff, Ring, Rubbed, StatAgent, StatWorld, Stranded};
use kn_units::{Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, Radians, Seconds};

use crate::lod::Hills;

/// The town's width, m, and its lanes' (3.65 m, the usual width of a main road's).
pub(super) const TOWN: f64 = 4_000.0;
const LANE: f64 = 3.65;
/// A bridge's rise over the carriageway under it, m, and its ramps' length on either side: 5.1 % at the steepest.
const RISE: f64 = 6.5;
const RAMP: f64 = 200.0;
/// A route's height samples.
const SAMPLES: usize = 800;
/// Air, kg/m³ and K.
const AIR: (f64, f64) = (1.225, 288.15);

/// A carriageway and its traffic.
pub(super) struct Street {
    pub(super) traffic: StatWorld,
    pub(super) road: Hills,
    /// Where it starts, east and north, m, and the way it goes.
    from: (f64, f64),
    way: (f64, f64),
}

/// `n` as a float.
pub(super) fn count(n: usize) -> f64 {
    f64::from(u32::try_from(n).unwrap_or(u32::MAX))
}

/// The town's carriageways' places across it, `3 k` going east and west and `2 k` north and south, m from its middle.
pub(super) fn lines(n: usize) -> Vec<f64> {
    let pitch = 0.6 * TOWN / count(n);
    (0..n).map(|i| pitch * (count(i) - 0.5 * count(n - 1))).collect()
}

/// A route of `kinds` round `ring` with `cars` in `lanes` lanes on it, evenly apart, going at `speed`.
pub(super) fn traffic(
    ring: Ring,
    kinds: Vec<Archetype>,
    (cars, lanes): (usize, usize),
    speed: MetersPerSecond,
) -> Option<StatWorld> {
    let gap = ring.length().value() * count(lanes) / count(cars);
    let of = u32::try_from(kinds.len()).ok()?;
    let capacity = kinds.first()?.capacity;
    let mut world = StatWorld::new(ring, kinds, KilogramsPerCubicMeter::new(AIR.0), Kelvin::new(AIR.1)?);
    for i in 0..cars {
        let (lane, id) = (u32::try_from(i % lanes).ok()?, u32::try_from(i).ok()?);
        let at = Meters::new(gap * (count(i / lanes) + count(i % lanes) / count(lanes)));
        world.add(StatAgent {
            id,
            archetype: lane % of,
            lane,
            at,
            speed,
            fuel: Kilograms::new(40.0),
            charge: capacity,
            engine: Kelvin::new(350.0)?,
            odometer: Meters::new(0.0),
            hours: Seconds::new(0.0),
            rubbed: Rubbed::default(),
            puff: Puff::default(),
            wheel: Radians::new(0.0),
            gear: 0,
            stranded: Stranded::No,
            breach: Breach::default(),
            flooded: kn_units::CubicMeters::new(0.0),
            last: 0,
        })?;
    }
    Some(world)
}

impl Street {
    /// The town's streets at scale `k`, `cars` cars and `lanes` lanes on each, of `kinds`.
    pub(super) fn town(k: usize, kinds: &[Archetype], each: (usize, usize)) -> Option<Vec<Self>> {
        let (across, along) = (lines(3 * k), lines(2 * k));
        let half = 0.5 * TOWN;
        let flat = |_: f64| 0.0;
        let over = |s: f64| bridges(&across, s - half);
        let mut out = Vec::new();
        for (i, &y) in across.iter().enumerate() {
            let way = if i % 2 == 0 { 1.0 } else { -1.0 };
            out.push(Self::new(((-half * way, y), (way, 0.0)), flat, kinds, each)?);
        }
        for (i, &x) in along.iter().enumerate() {
            let way = if i % 2 == 0 { 1.0 } else { -1.0 };
            // Its bridges stand the same way round from either end.
            out.push(Self::new(((x, -half * way), (0.0, way)), over, kinds, each)?);
        }
        Some(out)
    }

    fn new(
        (from, way): ((f64, f64), (f64, f64)),
        height: impl Fn(f64) -> f64,
        kinds: &[Archetype],
        each: (usize, usize),
    ) -> Option<Self> {
        let apart = TOWN / count(SAMPLES);
        let heights: Vec<Meters> = (0..SAMPLES).map(|i| Meters::new(height(apart * count(i)))).collect();
        let ring = Ring::new(Meters::new(apart), &heights)?;
        let speed = kinds.first()?.driver.desired * 0.9;
        let traffic = traffic(ring.clone(), kinds.to_vec(), each, speed)?;
        Some(Self { traffic, road: Hills(ring), from, way })
    }

    /// Where on the map (east, north and up, m) `at` along lane `lane` is.
    pub(super) fn place(&self, at: Meters, lane: u32) -> [f64; 3] {
        let (s, left) = (at.value(), LANE * (f64::from(lane) + 0.5));
        let (x, y) = self.way;
        [self.from.0 + x * s - y * left, self.from.1 + y * s + x * left, self.road.0.height(at).value()]
    }

    /// Blows `wind`, east and north, m/s, over it.
    pub(super) fn blow(&mut self, (east, north): (f64, f64)) {
        let (x, y) = self.way;
        // Its right-hand side is a quarter turn clockwise from its way.
        let wind = [east * x + north * y, east * y - north * x].map(MetersPerSecond::new);
        let along = 0.0..self.road.0.length().value();
        let blows = Blows { along, wind, current: [MetersPerSecond::new(0.0); 2] };
        self.traffic.blow(0, vec![blows]);
    }

    /// Its middle `share` of the way along it, east and north, m.
    pub(super) fn along(&self, share: f64) -> (f64, f64) {
        (self.from.0 + self.way.0 * TOWN * share, self.from.1 + self.way.1 * TOWN * share)
    }

    /// The way it goes, east and north.
    pub(super) fn way(&self) -> (f64, f64) {
        self.way
    }
}

/// The height at `y` across the town of a street on bridges over the carriageways at `across`: one over each where its
/// ramps have room, and one long viaduct where they have not.
fn bridges(across: &[f64], y: f64) -> f64 {
    let room = across.iter().zip(across.iter().skip(1)).all(|(a, b)| b - a >= 2.0 * RAMP);
    let ends = across.first().copied().zip(across.last().copied());
    if !room && ends.is_some_and(|(a, b)| (a..=b).contains(&y)) {
        return RISE;
    }
    let near = across.iter().map(|&c| libm::fabs(y - c)).fold(f64::INFINITY, f64::min);
    if near >= RAMP { 0.0 } else { 0.5 * RISE * (1.0 + libm::cos(core::f64::consts::PI * near / RAMP)) }
}

/// The player's drive round the middle of the town at 40 m/s: a block's four streets.
pub(super) struct Tour {
    corners: [(f64, f64); 4],
}

/// The player's speed, m/s.
pub(super) const DRIVES: f64 = 40.0;

impl Tour {
    /// Round the block between the town's two middlemost streets each way, at scale `k`.
    pub(super) fn new(k: usize) -> Self {
        let middle = |n: usize| {
            let l = lines(n);
            let at = |i: usize| l.get(i).copied().unwrap_or(0.0);
            (at(n / 2 - usize::from(n.is_multiple_of(2))), at(n / 2 + usize::from(!n.is_multiple_of(2))))
        };
        let ((south, north), (west, east)) = (middle(3 * k), middle(2 * k));
        Self { corners: [(west, south), (east, south), (east, north), (west, north)] }
    }

    /// Where the player is at `t` seconds, east and north, m, and the way they look.
    pub(super) fn at(&self, t: f64) -> ((f64, f64), (f64, f64)) {
        let [a, b, c, d] = self.corners;
        let sides = [(a, b), (b, c), (c, d), (d, a)];
        let long = |(p, q): ((f64, f64), (f64, f64))| libm::hypot(q.0 - p.0, q.1 - p.1);
        let round: f64 = sides.iter().map(|&s| long(s)).sum();
        let mut left = (DRIVES * t).rem_euclid(round.max(1.0));
        for side in sides {
            let l = long(side).max(1e-9);
            if left < l {
                let (p, q) = side;
                let way = ((q.0 - p.0) / l, (q.1 - p.1) / l);
                return ((p.0 + way.0 * left, p.1 + way.1 * left), way);
            }
            left -= l;
        }
        (a, (1.0, 0.0))
    }
}
