//! The weathers the scenes and the lab are set in (`weather.md` §8.2: Clear, Storm Front, Blizzard, Freezing Rain,
//! Thunderstorm), each a driver holding one set pressure system over an island and a moment of the year and day that
//! gives its weather over the map's centre. Births resume as the driver steps, so the weather goes on from there.

use kn_math::det;
use kn_units::{Meters, MetersPerSecond, Pascals, Seconds};
use kn_weather::{Globe, WeatherWorld};
use kn_weather_synoptic::driver::{PressureSystem, STEP};
use kn_weather_synoptic::{Calendar, Ground, Settings, SynopticDriver};

/// A settled summer high's radius, and how far off its middle the land lies, m: a light wind.
const SETTLED: f64 = 1_000_000.0;
const OFF: f64 = 100_000.0;
/// The height of the land under it, and how far it is from the sea, m.
const PLAIN: [f64; 2] = [50.0, 80_000.0];
/// The distance between the weather grid's cells, m: 256 cells over the 128 km world (`weather.md` §5.1).
pub const SPACING: f64 = 500.0;

/// The weather grid's side at ×1, cells.
pub const SIDE: usize = 256;

/// The island's mountain: its height and its spread, m.
const PEAK: f64 = 1_400.0;
const SPREAD: f64 = 16_000.0;

/// The sea round the island, m from the map's edge.
const SEA: f64 = 6_000.0;

/// A game day, s.
const DAY: f64 = 86_400.0;

/// A weather to set a scene in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Scenario {
    /// A high over the island on a summer's day.
    Clear,
    /// A 972 hPa cyclone crossing the island in autumn, its fronts' rain bands with it (W1).
    StormFront,
    /// A midwinter low's cold side: snow on a gale.
    Blizzard,
    /// A slow warm front in midwinter, its rain falling through the cold air a high to the north-east holds over the low
    /// ground: freezing rain below 200 m for half a day, snow on the mountain.
    FreezingRain,
    /// A low's warm sector on a summer afternoon: thunderstorms.
    Thunderstorm,
}

impl Scenario {
    /// Every weather, in the lab's order (`W` cycles them).
    pub const ALL: [Self; 5] = [Self::Clear, Self::StormFront, Self::Blizzard, Self::FreezingRain, Self::Thunderstorm];

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Clear => "clear",
            Self::StormFront => "storm front",
            Self::Blizzard => "blizzard",
            Self::FreezingRain => "freezing rain",
            Self::Thunderstorm => "thunderstorm",
        }
    }

    /// The next in the lab's cycle.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Clear => Self::StormFront,
            Self::StormFront => Self::Blizzard,
            Self::Blizzard => Self::FreezingRain,
            Self::FreezingRain => Self::Thunderstorm,
            Self::Thunderstorm => Self::Clear,
        }
    }

    /// The day of the short year (of 112 days) and the hour it starts at.
    const fn moment(self) -> (f64, f64) {
        match self {
            // Day 66 of 112 is the real year's day 215, mid-summer; day 9 is the real year's day 28, mid-winter.
            Self::Clear => (66.0, 12.0),
            Self::StormFront => (95.0, 9.0),
            Self::Blizzard => (9.0, 6.0),
            Self::FreezingRain => (9.0, 18.0),
            Self::Thunderstorm => (66.0, 14.0),
        }
    }

    /// The time it starts at, s.
    #[must_use]
    pub fn start(self) -> Seconds {
        let (day, hour) = self.moment();
        Seconds::new(day * DAY + hour * 3_600.0)
    }

    /// Its pressure systems on a map `world` wide at `start`: the one whose weather lies over the map, and for freezing
    /// rain the high whose cold air it rides over.
    fn systems(self, world: f64, start: f64) -> Vec<PressureSystem> {
        let own = self.system(world, start);
        if self != Self::FreezingRain {
            return vec![own];
        }
        let still = MetersPerSecond::new(0.0);
        let high = PressureSystem {
            east: Meters::new(world / 2.0 + 150_000.0),
            north: Meters::new(world / 2.0 + 300_000.0),
            peak: Pascals::new(2_600.0),
            radius: Meters::new(600_000.0),
            speed_east: still,
            ..own
        };
        vec![high, own]
    }

    /// Its own pressure system, placed so its weather lies over the map's centre.
    fn system(self, world: f64, start: f64) -> PressureSystem {
        // (offset of the centre from the map's centre east and north, peak Pa, radius, speed east, speed north)
        let (east, north, peak, radius, speed) = match self {
            Self::Clear => (0.0, 0.0, 2_000.0, 500_000.0, 3.0),
            Self::StormFront => (-60_000.0, 90_000.0, -4_100.0, 250_000.0, 12.0),
            Self::Blizzard => (40_000.0, 100_000.0, -4_200.0, 200_000.0, 8.0),
            Self::FreezingRain => (-200_000.0, -40_000.0, -3_000.0, 250_000.0, 2.0),
            Self::Thunderstorm => (-80_000.0, 110_000.0, -2_400.0, 260_000.0, 8.0),
        };
        let life = 4.0 * DAY;
        PressureSystem {
            east: Meters::new(world / 2.0 + east - speed * life / 2.0),
            north: Meters::new(world / 2.0 + north),
            born: Seconds::new(start - life / 2.0),
            life: Seconds::new(life),
            peak: Pascals::new(peak),
            radius: Meters::new(radius),
            speed_east: MetersPerSecond::new(speed),
            speed_north: MetersPerSecond::new(0.0),
            sways: Default::default(),
        }
    }

    /// Its weather over an island `side` cells of 500 m across, from the world's `seed`, at its start.
    #[must_use]
    pub fn world(self, side: usize, seed: u64) -> WeatherWorld {
        self.world_at(side, seed, self.start())
    }

    /// Its weather over an island `side` cells of 500 m across, from the world's `seed`, its system placed for
    /// `start` (for the lab's scrub through the day and the year).
    #[must_use]
    pub fn world_at(self, side: usize, seed: u64, start: Seconds) -> WeatherWorld {
        world_under(self.systems(real(side) * SPACING, start.value()), (seed, side, island(side)), start)
    }
}

/// The weather over low land far from the sea, `side` cells of 500 m across, from the world's `seed`, at `start`, a high having stood over it for days: clear, and the
/// calmer the nearer its middle.
#[must_use]
pub fn settled(side: usize, seed: u64, start: Seconds) -> WeatherWorld {
    let high = Scenario::Clear.system(real(side) * SPACING, start.value());
    let middle = Meters::new(0.5 * real(side) * SPACING);
    let (still, broad) = (MetersPerSecond::new(0.0), Meters::new(SETTLED));
    let high =
        PressureSystem { east: middle, north: middle + Meters::new(OFF), speed_east: still, radius: broad, ..high };
    let plain = Ground { height: Meters::new(PLAIN[0]), coast: Meters::new(PLAIN[1]) };
    world_under(vec![high], (seed, side, vec![plain; side.saturating_mul(side)]), start)
}

/// The weather that `systems` bring over `side` by `side` cells of 500 m of such land, from the world's `seed`, at `start`.
fn world_under(
    systems: Vec<PressureSystem>,
    (seed, side, grounds): (u64, usize, Vec<Ground>),
    start: Seconds,
) -> WeatherWorld {
    let settings =
        Settings { seed, calendar: Calendar::default(), mild: false, world: Meters::new(real(side) * SPACING) };
    // The driver as it would stand at the start with only these systems alive: no births before them.
    let spun = SynopticDriver::with_systems(settings, Vec::new()).steps();
    let steps = spun.saturating_add(whole(start.value().max(0.0) / STEP));
    let driver = SynopticDriver::from_parts(settings, steps, systems);
    WeatherWorld::from_driver(driver, Globe::default(), start, (side, Meters::new(SPACING), grounds))
}

/// The weather grid's side at `scale` times the cells of ×1: 256 √scale, so the cells grow with the scale.
#[must_use]
pub fn side(scale: u32) -> usize {
    let side = 256.0 * det::sqrt(f64::from(scale.max(1)));
    usize::try_from(whole(side + 0.5)).unwrap_or(SIDE)
}

/// An island `side` cells across: the sea round its edge, a mountain at its centre.
#[must_use]
pub fn island(side: usize) -> Vec<Ground> {
    let world = real(side) * SPACING;
    let mut grounds = Vec::with_capacity(side.saturating_mul(side));
    for row in 0..side {
        for column in 0..side {
            let (east, north) = ((real(column) + 0.5) * SPACING, (real(row) + 0.5) * SPACING);
            let edge = east.min(north).min(world - east).min(world - north);
            let (dx, dy) = (east - world / 2.0, north - world / 2.0);
            let height = PEAK * det::exp(-(dx * dx + dy * dy) / (2.0 * SPREAD * SPREAD));
            let coast = edge - SEA;
            let height = if coast > 0.0 { height } else { 0.0 };
            grounds.push(Ground { height: Meters::new(height), coast: Meters::new(coast) });
        }
    }
    grounds
}

/// A count as a double.
pub(crate) fn real(count: usize) -> f64 {
    f64::from(u32::try_from(count).unwrap_or(u32::MAX))
}

/// 2⁵², where a double's last bit is worth one.
const TWO52: f64 = 4_503_599_627_370_496.0;

/// A whole number from 0 to 2⁵² as an integer (the part below one dropped), read from its bits; anything else gives 0.
pub(crate) fn whole(value: f64) -> u64 {
    if !(0.0..TWO52).contains(&value) {
        return 0;
    }
    (value.floor() + TWO52).to_bits().saturating_sub(TWO52.to_bits())
}
