//! A day's own sky over the welded track: how warm the sun and the night make its rails.

use kn_couple_weather::Rails;
use kn_rail_network::{EdgeId, Network};
use kn_units::{DeltaKelvin, Kelvin, Meters, Seconds};
use kn_weather::WeatherWorld;

use crate::weather::scenario::{SPACING, Scenario, settled};

/// The map's side, weather cells, and where on it the track lies, m east.
const MAP: usize = 16;
const EAST: f64 = 3_000.0;
/// How often the rails are asked how warm they are, s.
const EVERY: f64 = 60.0;
/// How long before noon the day is begun, s: at four in the morning.
const BEFORE: f64 = 8.0 * 3_600.0;

/// The sky and the rails under it.
pub(super) struct Day {
    weather: WeatherWorld,
    rails: Rails,
    place: (Meters, Meters),
    now: f64,
    stepped: f64,
}

impl Day {
    /// Four in the morning of a clear day in July over `edge`. `None` where it lies off the map.
    pub(super) fn new(network: &mut Network, edge: EdgeId) -> Option<Self> {
        let start = Scenario::Clear.start() - Seconds::new(BEFORE);
        let weather = settled(MAP, 1, start);
        let north = 0.5 * SPACING * f64::from(u32::try_from(MAP).ok()?);
        let mut rails = Rails::new();
        let at = |[x, _, z]: [Meters; 3]| (x + Meters::new(EAST), Meters::new(north) - z);
        if !rails.keep((network, edge), &weather, at) {
            return None;
        }
        rails.step(network, &weather, start);
        let place = (Meters::new(EAST + 100.0), Meters::new(north));
        Some(Self { weather, rails, place, now: start.value(), stepped: start.value() })
    }

    /// Goes on by `dt`, `rate` of them a second of its own.
    pub(super) fn step(&mut self, network: &mut Network, dt: f64) {
        self.now += dt;
        while self.stepped + EVERY <= self.now {
            self.stepped += EVERY;
            self.weather.step(Seconds::new(self.stepped), 1);
            self.rails.step(network, &self.weather, Seconds::new(self.stepped));
        }
    }

    /// The hour of the day.
    pub(super) fn hour(&self) -> f64 {
        (self.now / 3_600.0).rem_euclid(24.0)
    }

    /// The air's temperature and the rails'.
    pub(super) fn warm(&self) -> Option<[Kelvin; 2]> {
        let (east, north) = self.place;
        let air = self.weather.around(Seconds::new(self.stepped), east, north)?.air;
        Some([air, self.rails.at(&self.weather, east, north)?.temperature()])
    }

    /// How much warmer its rails are than `laid`.
    pub(super) fn warmer(&self, laid: Kelvin) -> DeltaKelvin {
        self.warm().map_or(DeltaKelvin::new(0.0), |[_, rail]| DeltaKelvin::new(rail.value() - laid.value()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_align::Piece;

    /// A clear, light-winded July day over low land. Before dawn the rails are a little colder than the air; they are warmest between one and two, and by about as much as the railways
    /// reckon from the day's warmest air: half as much again in °C or 17 K more (Hunt), or 1.228 times and 9.7 K (Whittingham), as Cecen, Saltan and Acar's
    /// paper on Amtrak's rails gives them (acta.uni-obuda.hu, no. 165).
    #[test]
    fn a_july_day_warms_the_rails_as_the_railways_reckon() {
        let mut network = Network::new();
        let line = [Piece::Line { length: Meters::new(200.0) }];
        let edge = super::super::level(&mut network, (0.0, 0.0, 0.0), &line).unwrap();
        let mut day = Day::new(&mut network, edge).unwrap();
        let dawn = day.warm().unwrap().map(|t| t.to_celsius());
        let (mut air, mut rail) = (0.0_f64, [0.0; 2]);
        for _ in 0..102 {
            day.step(&mut network, 600.0);
            let [a, r] = day.warm().unwrap().map(|t| t.to_celsius());
            air = air.max(a);
            if r > rail[0] {
                rail = [r, day.hour()];
            }
        }
        println!("dawn {dawn:?}, warmest air {air:.1} °C, rail {rail:.1?}");
        assert!((-4.0..0.0).contains(&(dawn[1] - dawn[0])) && (13.0..14.5).contains(&rail[1]));
        for rule in [1.5 * air, air + 17.0, 1.228 * air + 9.7] {
            assert!((rail[0] - rule).abs() < 2.5, "{rail:?}, {rule}");
        }
    }
}
