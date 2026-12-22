//! An engine's air filter in the wet (`machines-engines.md` §3.1; `weather-precip.md` §4): the rain and the snow its intake
//! draws in, what stays in its paper, and how much harder the engine then has to pull its air through it.
//!
//! What falls hangs in the air by as much as its rate over the speed it falls at, so slow flakes are many times as thick in it
//! as drops. The engine draws that air in; a mouth that faces forward takes in what it drives into as well, for drops and
//! flakes go straight on where the air turns away. A pre-cleaner throws out most of the water, being heavy, and little of the
//! snow. The paper holds what water it can, then passes the rest to the engine; snow lies on it until the air melts it. The air
//! that is drawn through dries it, each kilogram taking up what it can before it stands at its wet-bulb temperature.
//!
//! Soaked paper takes three times the pull and paper packed with snow twelve (the design's range), in between by how much of
//! each it holds. That is over what dust does (`kn_wear::Filter`): `kn_engine`'s `Inputs::filter` is the product of the two.

use kn_math::det;
use kn_units::{
    CubicMetersPerSecond, DeltaKelvin, Kilograms, KilogramsPerSecond, MetersPerSecond, Seconds, SquareMeters,
};
use kn_weather_radiation::moist::{saturation, specific, vapour};
use kn_weather_synoptic::moisture::wet_bulb;
use kn_weather_synoptic::{PrecipKind, Sample};

/// The speed rain and snow fall at, m/s: a middling drop's (Gunn & Kinzer 1949) and a flake's.
const RAIN_FALLS: f64 = 6.5;
const SNOW_FALLS: f64 = 1.0;
/// How many times the pull is of a soaked element and of a packed one.
const SOAKED: f64 = 3.0;
const PACKED: f64 = 12.0;
/// Dry air's gas constant and heat, and the heat ice melts by.
const GAS: f64 = 287.04;
const HEAT: f64 = 1_005.0;
const FUSION: f64 = 3.34e5;
const FREEZING: f64 = 273.15;
/// The share of its water below which paper gives it up more and more slowly.
const LAST: f64 = 0.1;

/// An air filter in its box, and what the weather has put in it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WetFilter {
    /// The intake's mouth, and the share of it that faces the way the vehicle drives.
    pub mouth: SquareMeters,
    /// The share of the mouth that faces forward, 0 to 1.
    pub faces: f64,
    /// The share of the water, and of the snow, that gets past the pre-cleaner to the paper.
    pub past: [f64; 2],
    /// The most water the paper holds.
    pub soaks: Kilograms,
    /// The snow that packs it.
    pub packs: Kilograms,
    /// How much warmer the air reaches the paper than it is outside: the engine's heat in the box.
    pub warmed: DeltaKelvin,
    /// The water and the snow in it.
    water: f64,
    snow: f64,
}

impl WetFilter {
    /// A pickup's, dry: an 80 mm mouth in the wing, three tenths of it to the front; 5 m² of 110 g/m² paper that holds its own
    /// weight of water; a box that takes 0.5 kg of snow and drains four fifths of the water before the paper (estimates).
    #[must_use]
    pub const fn pickup() -> Self {
        Self {
            mouth: SquareMeters::new(0.005),
            faces: 0.3,
            past: [0.2, 0.9],
            soaks: Kilograms::new(0.55),
            packs: Kilograms::new(0.5),
            warmed: DeltaKelvin::new(0.0),
            water: 0.0,
            snow: 0.0,
        }
    }

    /// A tractor's or a loader's, dry: a capped stack over the bonnet with none of its mouth to the front and a spinner that throws out
    /// nine tenths of the water, over 9 m² of paper (estimates).
    #[must_use]
    pub const fn tractor() -> Self {
        Self {
            mouth: SquareMeters::new(0.012),
            faces: 0.0,
            past: [0.1, 0.8],
            soaks: Kilograms::new(1.0),
            packs: Kilograms::new(1.2),
            ..Self::pickup()
        }
    }

    /// `dt` in `weather` with the engine drawing `flow` and the vehicle driving at `speed`: the water that got through the paper
    /// to the engine.
    pub fn step(
        &mut self,
        weather: &Sample,
        flow: CubicMetersPerSecond,
        speed: MetersPerSecond,
        dt: Seconds,
    ) -> KilogramsPerSecond {
        let (flow, dt) = (flow.value().max(0.0), dt.value().max(0.0));
        let swept = self.faces.clamp(0.0, 1.0) * self.mouth.value().max(0.0) * speed.value().abs();
        // The air that turns into the mouth brings what hangs in it; what flies straight in is the rest of what it meets.
        let takes = flow.max(if flow > 0.0 { swept } else { 0.0 });
        let rate = weather.rate.value().max(0.0) * takes * dt;
        let [water, snow] = self.past;
        match weather.kind {
            PrecipKind::None | PrecipKind::Hail | PrecipKind::Sleet => {}
            PrecipKind::Drizzle | PrecipKind::Rain | PrecipKind::FreezingRain => {
                self.water += water * rate / RAIN_FALLS;
            }
            PrecipKind::WetSnow | PrecipKind::DrySnow => self.snow += snow * rate / SNOW_FALLS,
        }
        self.air(weather, flow, dt);
        self.snow = self.snow.min(self.packs.value());
        let over = (self.water - self.soaks.value()).max(0.0);
        self.water -= over;
        KilogramsPerSecond::new(if dt > 0.0 { over / dt } else { 0.0 })
    }

    /// The air drawn through it melts its snow and dries it.
    fn air(&mut self, weather: &Sample, flow: f64, dt: f64) {
        let outside = vapour(weather.temperature, weather.humidity);
        let warm = weather.temperature + self.warmed;
        let mass = flow * weather.pressure.value() / (GAS * warm.value()) * dt;
        let over = warm.value() - FREEZING;
        if over > 0.0 {
            let melts = (mass * HEAT * over / FUSION).min(self.snow);
            self.snow -= melts;
            self.water += melts;
        }
        let share = outside.value() / saturation(warm).value().max(1e-9);
        let wet = wet_bulb(warm, share);
        let held = specific(saturation(wet), weather.pressure) - specific(outside, weather.pressure);
        let all = self.water + self.snow;
        let damp = (all / (LAST * self.soaks.value().max(1e-9))).min(1.0);
        let dries = (mass * held.max(0.0) * damp).min(all);
        let from = dries.min(self.water);
        self.water -= from;
        self.snow = (self.snow - (dries - from)).max(0.0);
    }

    /// `water` thrown over its mouth and drawn in: a ford's bow wave, a hose.
    pub fn splash(&mut self, water: Kilograms) {
        self.water = (self.water + water.value().max(0.0)).min(self.soaks.value());
    }

    /// A new, dry element, or the old one shaken clear and dried on a bench.
    pub fn renew(&mut self) {
        (self.water, self.snow) = (0.0, 0.0);
    }

    /// The water and the snow in it.
    #[must_use]
    pub const fn holds(&self) -> [Kilograms; 2] {
        [Kilograms::new(self.water), Kilograms::new(self.snow)]
    }

    /// How many times as hard it is to pull air through as when dry: 1 to 12.
    #[must_use]
    pub fn restricts(&self) -> f64 {
        let share = |held: f64, most: f64| det::clamp(held / most.max(1e-9), 0.0, 1.0);
        let wet = 1.0 + (SOAKED - 1.0) * share(self.water, self.soaks.value());
        let snowy = share(self.snow, self.packs.value());
        wet + (PACKED - wet) * snowy
    }
}

#[cfg(test)]
mod tests;
