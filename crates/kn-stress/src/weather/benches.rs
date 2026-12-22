//! The weather lab's benches (`weather.md` §8.2), each a [`Storm`] on the 128 km island under a scenario the lab
//! picks: the map and its time skip, the sky's light, a mud site under the weather, the wind at a crane's boom tip
//! and a mast's top, the town's grid under lightning, and one of the monster scenes W1–W5.

use kn_units::Meters;

use super::budget::{WeatherKind, cranes, town, town_width};
use super::scenario::{SPACING, Scenario, real, side};
use super::storm::{Gauge, Grounded, Storm};
use super::town::BOOM;
use crate::terrain::TerrainKind;

/// The seed every bench's weather is spun from.
const SEED: u64 = 0x5EED;

/// A mast's anemometer, 10 m up (WMO No. 8, the standard height of the surface wind).
const MAST: f64 = 10.0;

/// The weather lab's benches.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WeatherBench {
    /// 1: the island's weather, its lows and highs moving, skipped ahead by the hour, the day or the month,
    /// and a river off the mountain that rises with them.
    Map,
    /// 2: the sun and the sky over the map's centre: the sun's height, the light reaching the ground, the sky's
    /// longwave; and the yard: parked pickups' roofs, a road and a bridge.
    Sky,
    /// 3: T2's mud site under the weather at the map's centre, its puddles fed and its patches laid each second.
    Ground,
    /// 4: a cup anemometer on a 45 m boom tip and another on a 10 m mast at the map's centre.
    Wind,
    /// 5: Scene D's town under the weather, its spans struck, beside ten cranes.
    Lightning,
    /// 6: a monster scene at a scale (1, 2, 4 or 8 times).
    Monster(WeatherKind, u32),
}

impl WeatherBench {
    /// The bench with key `n` (1 to 6); bench 6 opens on W1 at ×1.
    #[must_use]
    pub const fn numbered(n: u32) -> Option<Self> {
        match n {
            1 => Some(Self::Map),
            2 => Some(Self::Sky),
            3 => Some(Self::Ground),
            4 => Some(Self::Wind),
            5 => Some(Self::Lightning),
            6 => Some(Self::Monster(WeatherKind::Front, 1)),
            _ => None,
        }
    }

    /// Its key.
    #[must_use]
    pub const fn number(self) -> u32 {
        match self {
            Self::Map => 1,
            Self::Sky => 2,
            Self::Ground => 3,
            Self::Wind => 4,
            Self::Lightning => 5,
            Self::Monster(..) => 6,
        }
    }

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Map => "map and time skip",
            Self::Sky => "sun, sky and yard",
            Self::Ground => "mud under the weather",
            Self::Wind => "boom tip and mast",
            Self::Lightning => "town under lightning",
            Self::Monster(..) => "monster scene",
        }
    }

    /// Whether its weather is the lab's scenario; a monster scene has its own.
    #[must_use]
    pub const fn takes_scenario(self) -> bool {
        !matches!(self, Self::Monster(..))
    }

    /// The bench under `scenario` (a monster scene keeps its own).
    #[must_use]
    pub fn build(self, scenario: Scenario) -> Storm {
        if let Self::Monster(kind, k) = self {
            return kind.build(k);
        }
        let cells = side(1);
        let width = real(cells) * SPACING;
        let middle = (Meters::new(width / 2.0), Meters::new(width / 2.0));
        let storm = Storm::new(scenario.world(cells, SEED), scenario.start());
        match self {
            Self::Ground => {
                // The site's corner placed as W2's, at the map's centre.
                let corner = (Meters::new(-width / 2.0), Meters::new(width / 2.0));
                storm.with_site(Grounded::new(TerrainKind::Mud.build(1), corner, middle))
            }
            Self::Wind => storm.with_gauges(vec![
                Gauge { at: middle, height: Meters::new(BOOM) },
                Gauge { at: middle, height: Meters::new(MAST) },
            ]),
            Self::Lightning => storm.with_town(town(1, middle)).with_gauges(cranes(1, middle, town_width(1))),
            // On the plain south-west of the mountain, some 100 m up, not on its top.
            Self::Sky => storm.with_yard((Meters::new(0.3 * width), Meters::new(0.3 * width))),
            Self::Map => {
                let river = super::river::west(storm.weather());
                storm.with_river(river)
            }
            Self::Monster(..) => storm,
        }
    }
}
