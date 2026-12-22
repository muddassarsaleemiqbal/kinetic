//! Sea and land breezes (`weather-synoptic.md` §2.3; Simpson 1994, *Sea Breeze and Local Winds*). By day the land warms and the sea
//! does not, and past 3 K between them a breeze sets in from the sea, 2 to 6 m/s of it, 15 to 25 km inland; by night the land cools
//! under the sea and a gentler one blows out. Either gives way to a stronger wind. The strength for each kelvin and the wind that
//! drowns it are estimates that give Simpson's range over this climate's summer days.

use kn_units::{Meters, MetersPerSecond, Seconds};

use crate::climate::{Calendar, Climate};
use crate::wind::Wind;

/// The least difference that makes a breeze, K, how much a kelvin more makes, m/s, and the most a sea and a land breeze blow, m/s.
const LEAST: f64 = 3.0;
const EACH: f64 = 1.0;
const SEA_MOST: f64 = 6.0;
const LAND_MOST: f64 = 2.0;
/// How far from the shore it reaches, inland or out to sea, m, and where the land's own warmth is read, m inland.
const REACH: f64 = 20_000.0;
const INLAND: Meters = Meters::new(20_000.0);
/// The wind that leaves no breeze, m/s.
const DROWNS: f64 = 8.0;

/// How strongly the breeze blows onshore on the shore at `time` under `cloud` cover (0 to 1); less than nothing offshore, at night.
#[must_use]
pub fn onshore(climate: &Climate, calendar: &Calendar, time: Seconds, cloud: f64) -> MetersPerSecond {
    let (season, hour) = (calendar.season(time), calendar.hour(time));
    let inland = climate.continentality(INLAND);
    let land = climate.temperature(season, inland) + climate.daily(hour, cloud, season, inland);
    let warmer = (land - climate.temperature(season, 0.0)).value();
    let past = EACH * (warmer.abs() - LEAST).max(0.0);
    MetersPerSecond::new(if warmer > 0.0 { past.min(SEA_MOST) } else { -past.min(LAND_MOST) })
}

/// The wind at a place `coast` inland (negative out at sea) with a breeze of `strength` on the shore and `wind` blowing, `inward`
/// the way from the shore inland, east and north, of length 1 or none.
#[must_use]
pub fn blown(wind: Wind, strength: MetersPerSecond, inward: [f64; 2], coast: Meters) -> Wind {
    let left = (1.0 - wind.speed().value() / DROWNS).max(0.0);
    let near = (1.0 - (coast.value() / REACH) * (coast.value() / REACH)).max(0.0);
    let v = strength.value() * left * near;
    let [east, north] = inward;
    Wind { east: wind.east + MetersPerSecond::new(v * east), north: wind.north + MetersPerSecond::new(v * north) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::climate::DAY;

    /// At 15:00 on day 64 of 112, the climate's warmest (real day 28 + 182.6), 20 km inland is 1 − e^(−20/35) = 0.4353 land: 2.176 K
    /// over the coast for the season, 4.459 for the hour, 6.635 in all, so 3.635 m/s blow in on the shore. At 03:00 it is
    /// 2.283 K under it and nothing stirs, nor under a whole sky of cloud. Half way in, in 2 m/s of wind, 0.75² of it is left.
    #[test]
    fn a_summer_afternoon_draws_the_sea_air_in() {
        let (climate, calendar) = (Climate::default(), Calendar::default());
        let at = |hour: f64, cloud: f64| {
            onshore(&climate, &calendar, Seconds::new(64.0 * DAY + hour * 3_600.0), cloud).value()
        };
        assert!((at(15.0, 0.0) - 3.635).abs() < 0.01, "{}", at(15.0, 0.0));
        assert!(at(3.0, 0.0).abs() < f64::EPSILON && at(15.0, 1.0) < 0.5, "{} {}", at(3.0, 0.0), at(15.0, 1.0));
        let wind = Wind { east: MetersPerSecond::new(0.0), north: MetersPerSecond::new(2.0) };
        let half = blown(wind, MetersPerSecond::new(4.0), [1.0, 0.0], Meters::new(10_000.0));
        assert!((half.east.value() - 4.0 * 0.75 * 0.75).abs() < 1e-12 && half.north == wind.north);
    }
}
