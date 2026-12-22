//! The map bench's river (`weather-precip.md` §1.2): off the mountain's west side and over the plain to the west coast,
//! 30 m wide between banks 2.5 m high, fed by a twelfth-of-a-turn slice of the land above it.

use kn_couple_weather::{Catchment, River};
use kn_units::{CubicMetersPerSecond, Meters};
use kn_water_surface::{Plain, Reach, Station};
use kn_weather::WeatherWorld;

use super::scenario::real;

/// Its first station and its mouth, m east of the map's west edge, and the kilometres between.
const HEAD: f64 = 16_000.0;
const REACHES: u32 = 10;
/// Its slope over that plain: 15 m down to 1 m at the coast.
const SLOPE: f64 = 0.0014;
/// Half the angle of its land as seen from the mountain's top, by its tangent: 15° either side of due west.
const SLICE: f64 = 0.267_949;
/// What it runs at in settled weather.
const STEADY: CubicMetersPerSecond = CubicMetersPerSecond::new(8.0);

/// The river on `weather`'s island.
#[must_use]
pub(super) fn west(weather: &WeatherWorld) -> River {
    let middle = 0.5 * real(weather.grid().size()) * weather.grid().spacing().value();
    let land = Catchment::within(weather, |east, north| {
        let (out, off) = (middle - east.value(), (north.value() - middle).abs());
        east.value() > HEAD && out > 0.0 && off < SLICE * out
    });
    let station = |n: u32| {
        let down = 1_000.0 * f64::from(n);
        let bed = Meters::new(15.0 - SLOPE * down);
        // The map's own axes: x east and z south of its south-west corner.
        Station { at: [HEAD - down, -middle], width: Meters::new(30.0), bed, surface: bed }
    };
    let plain = Plain { banks: Meters::new(2.5), rise: 0.005, roughness: 0.05 };
    let stations = (0..=REACHES).map(station).collect();
    River::new(weather, land, Reach { stations, roughness: 0.035, slope: SLOPE, plain: Some(plain) }, STEADY)
}

#[cfg(test)]
mod tests {
    use crate::weather::{Scenario, WeatherBench};

    /// The map bench's river drains 600 km² (15° either side of west from 48 km of coast plain to the top, 617 km² less
    /// the cells its edges cut) and runs well inside its banks in settled weather.
    #[test]
    fn the_map_bench_has_a_river() {
        let storm = WeatherBench::Map.build(Scenario::Clear);
        let river = storm.river().unwrap();
        let area = river.catchment().area(storm.weather()).value() / 1e6;
        assert!((area - 617.0).abs() < 15.0, "{area} km²");
        let ford = *river.reach().stations.get(5).unwrap();
        let depth = (ford.surface - ford.bed).value();
        assert!((0.3..0.8).contains(&depth), "{depth} m");
    }
}
