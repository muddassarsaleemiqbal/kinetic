//! The weather scenes and their budgets (`weather.md` §5.1, §5.2).

use kn_units::{Meters, Seconds};

use super::scenario::{SPACING, Scenario, real, side};
use super::storm::{Gauge, Grounded, Storm};
use super::town::{BOOM, CRANES, Town};
use super::traffic::traffic;
use crate::terrain::TerrainKind;

/// A weather scene's weather-only budget: per 60 fps frame at ×1, and the scaling targets (`weather.md` §5.2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WeatherBudget {
    /// The average allowed at ×1, ms.
    pub average: f64,
    /// The worst frame allowed at ×1, ms.
    pub worst: f64,
    /// The averages allowed at ×2, ×4 and ×8, ms.
    pub scaled: [f64; 3],
    /// The most `average(×8) / average(×1)` may be.
    pub ratio: f64,
}

/// The weather scenes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum WeatherKind {
    /// W1: a 972 hPa cyclone and its fronts crossing the 128 km island, over a hundred vehicles on its rutted roads and
    /// its mixed ground.
    Front,
    /// W2: a blizzard over T6's construction site, ten cranes' boom-tip anemometers reading its wind.
    Blizzard,
    /// W3: a thunderstorm over Scene D's town grid, its spans struck, its arresters clamping, its breakers tripping,
    /// beside ten cranes.
    Lightning,
    /// W4: the year skipped a day a frame under 100 parked vehicles, the ground read at 1,000 rutted patches.
    Skip,
    /// W5: a summer storm's fronts and thunderstorms at once over the hundred vehicles, the town's grid, the cranes and
    /// the boats and helicopters off the coast.
    Everything,
}

impl WeatherKind {
    /// Every scene, in the design's order.
    pub const ALL: [Self; 5] = [Self::Front, Self::Blizzard, Self::Lightning, Self::Skip, Self::Everything];

    /// Its short name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Front => "W1-front",
            Self::Blizzard => "W2-blizzard",
            Self::Lightning => "W3-lightning",
            Self::Skip => "W4-skip",
            Self::Everything => "W5-everything",
        }
    }

    /// A scene by its short name or its number (`w1`, `front`, `W1-front`).
    #[must_use]
    pub fn by_name(name: &str) -> Option<Self> {
        let lower = name.to_ascii_lowercase();
        Self::ALL.into_iter().find(|k| {
            let n = k.name().to_ascii_lowercase();
            n == lower || n.split('-').any(|part| part == lower)
        })
    }

    /// Its budget (`weather.md` §5.2). W4's is a 24 h skip's (WTH-19), its average and worst alike; its scaled
    /// rows wait to be set again from the skip method with ×1's, so they hold ×1's times the scale.
    #[must_use]
    pub const fn budget(self) -> WeatherBudget {
        match self {
            Self::Front => WeatherBudget { average: 0.30, worst: 0.45, scaled: [0.60, 1.25, 2.50], ratio: 8.5 },
            Self::Blizzard => WeatherBudget { average: 0.33, worst: 0.50, scaled: [0.66, 1.35, 2.70], ratio: 8.5 },
            Self::Lightning => WeatherBudget { average: 0.27, worst: 0.60, scaled: [0.54, 1.10, 2.20], ratio: 8.8 },
            Self::Skip => WeatherBudget { average: 50.0, worst: 50.0, scaled: [100.0, 200.0, 400.0], ratio: 8.5 },
            Self::Everything => WeatherBudget { average: 0.40, worst: 0.75, scaled: [0.80, 1.65, 3.30], ratio: 8.3 },
        }
    }

    /// The weather it is set in.
    #[must_use]
    pub const fn scenario(self) -> Scenario {
        match self {
            Self::Front => Scenario::StormFront,
            Self::Blizzard => Scenario::Blizzard,
            Self::Lightning | Self::Everything => Scenario::Thunderstorm,
            Self::Skip => Scenario::Clear,
        }
    }

    /// The scene at `scale` (1, 2, 4 or 8 times): the weather grid's cells and everything it reaches `scale` times
    /// ×1's.
    #[must_use]
    pub fn build(self, scale: u32) -> Storm {
        let k = scale.max(1);
        let cells = side(k);
        let width = real(cells) * SPACING;
        let middle = (Meters::new(width / 2.0), Meters::new(width / 2.0));
        let scenario = self.scenario();
        let storm = Storm::new(scenario.world(cells, 0x5EED), scenario.start());
        match self {
            // T5's world runs east and south from its corner at the map's south-west corner.
            Self::Front => storm.with_site(traffic(k, width, middle)),
            // T6's site at the map's centre.
            Self::Blizzard => {
                let site = TerrainKind::Everything.build(k);
                let corner = (Meters::new(-width / 2.0), Meters::new(width / 2.0));
                storm.with_site(Grounded::new(site, corner, middle)).with_gauges(cranes(k, middle, 300.0))
            }
            Self::Lightning => storm.with_town(town(k, middle)).with_gauges(cranes(k, middle, town_width(k))),
            Self::Skip => storm
                .skipping(Seconds::new(86_400.0))
                .with_parked(&lattice(PARKED.saturating_mul(k), width))
                .with_probes(lattice(PATCHES.saturating_mul(k), width)),
            Self::Everything => storm
                .with_site(traffic(k, width, middle))
                .with_offshore(offing(width), k)
                .with_town(town(k, middle))
                .with_gauges(cranes(k, middle, town_width(k))),
        }
    }
}

/// Off the island's west coast halfway up a map `width` wide, 3 km out at sea: the coast lies 6 km in from the edge
/// ([`super::scenario::island`]).
const fn offing(width: f64) -> (Meters, Meters) {
    (Meters::new(3_000.0), Meters::new(width / 2.0))
}

/// The town's width at scale `k`: 16 km at ×1, so its 1.5 km feeders keep a gap between them, as far apart at every
/// scale.
pub(crate) fn town_width(k: u32) -> f64 {
    16_000.0 * kn_math::det::sqrt(f64::from(k))
}

/// Scene D's town at scale `k` round `middle`.
pub(super) fn town(k: u32, middle: (Meters, Meters)) -> (Town, Vec<kn_weather_lightning::Target>) {
    Town::new(k, 0x5EED, middle, Meters::new(town_width(k)))
}

/// [`CRANES`] `k` cranes' boom tips in a line `across` m long through `middle`, a third of a pitch north of it.
pub(super) fn cranes(k: u32, middle: (Meters, Meters), across: f64) -> Vec<Gauge> {
    let n = CRANES.saturating_mul(k);
    (0..n)
        .map(|c| {
            let along = (f64::from(c) + 0.5) / f64::from(n) - 0.5;
            let at = (Meters::new(middle.0.value() + along * across), middle.1);
            Gauge { at, height: Meters::new(BOOM) }
        })
        .collect()
}

/// W4's parked vehicles and rutted patches at ×1.
const PARKED: u32 = 100;
const PATCHES: u32 = 1_000;

/// `n` places spread over a map `width` wide.
fn lattice(n: u32, width: f64) -> Vec<(Meters, Meters)> {
    // A Fibonacci lattice: evenly spread and the same every run.
    let golden = 0.618_033_988_749_895;
    (0..n)
        .map(|i| {
            let f = f64::from(i);
            let east = ((f * golden).fract() * 0.8 + 0.1) * width;
            let north = ((f + 0.5) / f64::from(n) * 0.8 + 0.1) * width;
            (Meters::new(east), Meters::new(north))
        })
        .collect()
}
