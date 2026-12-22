//! A pickup's cab standing shut in the open: its glass lets the sun in onto the dash and the seats, whose heat the air inside cannot carry off, so it
//! bakes (`weather-radiation.md` §3.3). Its heat network is the machine's own kind (`kn_net::heat`), its outside `kn_couple_weather::Soaked`'s.
//!
//! The glass, the steel and the trim are an ordinary double cab's by size, and their films ISO 6946:2017's inside still-air ones: estimates. A shut car's air
//! stands about 22 K over the day's after an hour in the sun (C. McLaren, J. Null and J. Quinn, "Heat stress from enclosed vehicles", *Pediatrics* 116(1),
//! 2005), which the tests hold it to.

use kn_couple_weather::{Day, Panel, Soaked};
use kn_math::{DQuat, DVec3};
use kn_net::heat::{Conductance, HeatCapacity, Outside, Sky};
use kn_net::{Domain, Handle, Network};
use kn_units::{
    JoulesPerKelvin, Kelvin, Meters, MetersPerSecond, Seconds, SquareMeters, Watts, WattsPerKelvin, WattsPerSquareMeter,
};
use kn_weather::WeatherWorld;

/// The glass: each pane's way out and its area, m²: the windscreen, the back light and the sides.
const PANES: [(DVec3, f64); 4] = [
    (DVec3::new(0.80, 0.60, 0.0), 1.0),
    (DVec3::new(-0.98, 0.20, 0.0), 0.5),
    (DVec3::new(0.0, 0.34, 0.94), 0.8),
    (DVec3::new(0.0, 0.34, -0.94), 0.8),
];
/// The shares of sunlight a pane of 4 mm green car glass lets through to stay (0.60, less the 0.15 of it a dark trim throws back) and takes in, and its longwave emissivity (ISO 9050's class of tinted
/// float glass; Incropera & DeWitt 2011, Table A.11).
const GLASS: [f64; 3] = [0.51, 0.33, 0.84];
/// The heat capacities of the glass, the roof with its lining, what the sun falls on inside, and the air, J/K: 31 kg of glass, 14 kg of steel with
/// 3 kg of lining, the skin of the dash and seats, 3 m³ of air.
const HOLDS: [f64; 4] = [26e3, 11e3, 24e3, 3.6e3];
/// How freely the air inside takes heat from the glass, from the roof through its lining, and from the dash and seats, and gives it through its vents (2) and its shaded
/// doors and floor (12), W/K; and what the hot trim's glow gives the glass, W/K.
const TAKES: [f64; 3] = [24.0, 6.0, 38.0];
const VENTS: WattsPerKelvin = WattsPerKelvin::new(14.0);
const GLOW: WattsPerKelvin = WattsPerKelvin::new(20.0);
/// The roof's area, m².
const ROOF: f64 = 2.2;
/// The longest step of its network, s.
const STEP: f64 = 10.0;
/// The 2 m wind's share of the 10 m wind (FAO-56 eq. 47), and the ground's share of sunlight thrown back.
const TWO_METRE: f64 = 0.748;
const GROUND: f64 = 0.2;

/// What the day's air at `air` is to the cab's through its vents.
fn vented(air: Kelvin) -> Sky {
    Sky { air, ua: VENTS, sunlight: Watts::new(0.0), longwave: WattsPerSquareMeter::new(0.0) }
}

/// A shut cab.
pub(super) struct Cabin {
    net: Network<f64>,
    outside: Soaked,
    air: Handle<HeatCapacity>,
    /// The day's air through its vents.
    vents: Handle<Outside>,
}

impl Cabin {
    /// One whose roof takes in `(absorbs, emits)`, as warm as the air at `start`.
    pub fn new((absorbs, emits): (f64, f64), start: Kelvin) -> Self {
        let mut net = Network::default();
        let [glass, roof, trim, air] = [(); 4].map(|()| net.node(Domain::Thermal));
        let [on_glass, on_roof, on_trim, on_air] = HOLDS.map(JoulesPerKelvin::new);
        for (node, holds) in [(glass, on_glass), (roof, on_roof), (trim, on_trim)] {
            net.add(HeatCapacity::new(node, holds, start));
        }
        let inside = net.add(HeatCapacity::new(air, on_air, start));
        let vents = net.add(Outside::new(air, SquareMeters::new(0.0), 0.0, vented(start)));
        for (node, freely) in [glass, roof, trim].into_iter().zip(TAKES) {
            net.add(Conductance::new(node, air, WattsPerKelvin::new(freely)));
        }
        net.add(Conductance::new(trim, glass, GLOW));
        let mut outside = Soaked::new(&mut net, Some(trim));
        for (faces, area) in PANES {
            let [passes, takes, emits] = GLASS;
            let pane = Panel { faces: faces.normalize(), area: SquareMeters::new(area), takes, emits, passes };
            outside.panel(&mut net, glass, pane, start);
        }
        let top = Panel { faces: DVec3::Y, area: SquareMeters::new(ROOF), takes: absorbs, emits, passes: 0.0 };
        outside.panel(&mut net, roof, top, start);
        Self { net, outside, air: inside, vents }
    }

    /// `dt` passes in `day`, the truck standing with its nose to the east.
    pub fn stand(&mut self, day: &Day, dt: Seconds) {
        if let Some(vents) = self.net.get_mut(self.vents) {
            vents.set(vented(day.air.0));
        }
        self.outside.stand(&mut self.net, (DQuat::IDENTITY, DVec3::ZERO), day);
        let steps = (dt.value() / STEP).ceil().max(1.0);
        let mut left = steps;
        while left > 0.0 {
            left -= 1.0;
            let _ = self.net.step(Seconds::new(dt.value() / steps));
        }
    }

    pub fn save(&self) -> Result<Vec<u8>, String> {
        self.net.save().map_err(|e| format!("saving a cab's heat: {e}"))
    }

    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        self.net.load(bytes).map_err(|e| format!("loading a cab's heat: {e}"))
    }

    /// The air inside.
    pub fn air(&self) -> Option<Kelvin> {
        self.net.get(self.air).map(HeatCapacity::temperature)
    }
}

/// The day at `at` on the map under `weather` at `now`, over ground about as warm as its air.
pub(super) fn day(weather: &WeatherWorld, at: (Meters, Meters), now: Seconds) -> Option<Day> {
    let sample = weather.weather(at.0, at.1)?;
    let light = weather.light(now, at.0, at.1, weather.height(at.0, at.1)?)?;
    let wind = MetersPerSecond::new(sample.wind.speed().value() * TWO_METRE);
    Some(Day::of(&light, (sample.temperature, DVec3::X * wind.value()), (sample.temperature, GROUND)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_weather_radiation::Irradiance;

    /// A summer's early afternoon as McLaren's: 30 °C, a clear 850 W/m² with the sun 60° up, a light wind. The shut cab's air stands 22 K over the day's after
    /// an hour, within the spread of their sixteen days (5 K), most of it in the first half; a white roof takes a little off.
    #[test]
    fn a_shut_cab_bakes_in_the_sun() {
        let air = Kelvin::from_celsius(30.0).unwrap();
        let flux = WattsPerSquareMeter::new;
        let sun = DVec3::new(0.3, 0.866, 0.4).normalize();
        let sunlight = Irradiance { direct: flux(870.0), diffuse: flux(110.0), global: flux(850.0) };
        let day = Day {
            sun: (sun, sun.y),
            sunlight: (sunlight, flux(1_325.0)),
            longwave: flux(370.0),
            air: (air, DVec3::X * 1.5),
            ground: (air, GROUND),
        };
        let rises = |paint| {
            let mut cab = Cabin::new(paint, air);
            [30.0, 30.0].map(|minutes| {
                cab.stand(&day, Seconds::new(60.0 * minutes));
                cab.air().unwrap().value() - air.value()
            })
        };
        let ([half, hour], [_, white]) = (rises((0.98, 0.98)), rises((0.26, 0.90)));
        assert!((hour - 22.0).abs() < 5.0 && half > 0.7 * hour, "{half} then {hour} K");
        assert!(white < hour - 1.0 && white > 0.6 * hour, "{white} against {hour} K");
    }
}
