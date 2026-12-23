//! A windscreen under the weather (`weather-precip.md` §4, "visibility, glazing, wipers and lamps"): what lands on the
//! glass, what stays, and how much can be seen through it.
//!
//! - **The glass** is a column of 5 mm of glass under the sun, the sky, the wind of its own speed and the rain, warm air on
//!   its inside where a demister blows ([`kn_weather_radiation::ground`]), so it takes dew and hoarfrost on a clear night,
//!   its water freezes, and its ice melts by what heat reaches it.
//! - **What lands:** drops falling at `v_t` meet glass tilted `θ` from level and moving at `v` at the rate
//!   `cos θ + (v / v_t) sin θ` of the rain on level ground, so a fast car meets several times the rain.
//!   Of snow only the share `1 / v_n` stays, `v_n` its speed in m/s square on to the glass: the rest bounces and blows off (the sticking
//!   efficiency of ISO 12494:2001's and Makkonen's wet snow, *Phil. Trans. R. Soc. A* 358, 2000; dry snow sticks less still).
//! - **What stays:** beads hold to clean glass up to [`BEADS`]; what is over them runs off within a second or so, sooner
//!   with speed. Snow lies loose until the glass is warm under it, and snow that comes off a cab's roof over the bonnet
//!   lands on it in its turn ([`Screen::covers`]). A blade sweeps off up to [`SWEEPS`] of loose snow and cannot shift more.
//! - **What is seen through it:** a bead bends the light that goes through it out of its way, so only the glass between
//!   beads shows the road. Half-spheres `D` across cover `3 m / (ρ D)` of the glass for a film `m`, and beads strewn at
//!   random leave `exp(−that)` of it bare. Frost and snow scatter as their grains do, `Q = 2` of the area their mass spreads
//!   to: `exp(−3 m / (ρ_i d))` in grains `d` across. Smooth ice lets light through but not a sharp view, and counts as beads.

use kn_math::det;
use kn_units::{
    JoulesPerCubicMeterKelvin, Kelvin, KilogramsPerSquareMeter, Meters, MetersPerSecond, Radians, Seconds,
    WattsPerMeterKelvin, WattsPerSquareMeter, WattsPerSquareMeterKelvin,
};
use kn_weather_radiation::ground::{Base, Column, Layer, Skin, Surroundings};
use kn_weather_synoptic::PrecipKind;

/// The glass: its thickness, m, conductivity, W/(m·K), and heat capacity, J/(m³·K) (soda-lime glass; Incropera & DeWitt
/// 2011, table A.3: 1.4 W/(m·K), 2500 kg/m³, 750 J/(kg·K)), and what of the sunlight it takes in and its emissivity.
const GLASS: (f64, f64, f64) = (5e-3, 1.4, 2_500.0 * 750.0);
const TAKES: f64 = 0.15;
const EMITS: f64 = 0.84;
/// The film inside a still cab, W/(m²·K) (ISO 6946's 7.7 for a wall's inside), and with a demister blowing on it, an estimate
/// for its slot's jet.
pub(crate) const STILL: f64 = 7.7;
const BLOWN: f64 = 40.0;
/// The most water beads hold on clean glass before they run, kg/m²: an estimate, a tenth of a millimetre.
pub const BEADS: f64 = 0.1;
/// The time what is over that takes to run off standing glass, s, and the speed that halves it, m/s.
const RUNS: f64 = 2.0;
const STREAMS: f64 = 15.0;
/// How fast rain and snow fall, m/s: a 2 mm drop's 6.5 (Gunn & Kinzer 1949) and a flake's 1.2.
const RAIN_FALLS: f64 = 6.5;
const SNOW_FALLS: f64 = 1.2;
/// What a blade can still sweep off, kg/m²: about a centimetre of fresh snow. More than that it cannot shift, and a real blade
/// rides over it or stalls. The figure is an estimate, from what a blade's own spring force can push.
pub const SWEEPS: KilogramsPerSquareMeter = KilogramsPerSquareMeter::new(1.0);

/// A bead's width and a frost or snow grain's, m, and the densities of water and ice, kg/m³.
const BEAD: f64 = 1.5e-3;
const GRAIN: f64 = 0.2e-3;
const WATER: f64 = 1_000.0;
const ICE: f64 = 917.0;
const FREEZING: f64 = 273.15;

/// A pane of glass and what lies on it.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Screen {
    /// The glass, with its water, ice and frost.
    glass: Column,
    /// The loose snow on it.
    snow: KilogramsPerSquareMeter,
    /// Its tilt from level.
    tilt: Radians,
}

/// The weather a screen moves through.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Meets {
    /// The sun, sky, air and wind it stands in, and the rain on level ground (0 where it snows).
    pub around: Surroundings,
    /// What falls and how fast, on level ground.
    pub falls: (PrecipKind, kn_units::KilogramsPerSquareMeterSecond),
    /// The speed it drives into it at.
    pub speed: MetersPerSecond,
}

impl Screen {
    /// Clean, dry glass tilted `tilt` from level, all of it at `start`.
    #[must_use]
    pub fn new(tilt: Radians, start: Kelvin) -> Self {
        let layer = Layer {
            thickness: Meters::new(GLASS.0),
            conductivity: WattsPerMeterKelvin::new(GLASS.1),
            heat_capacity: JoulesPerCubicMeterKelvin::new(GLASS.2),
            cells: 2,
        };
        let film = WattsPerSquareMeterKelvin::new(STILL);
        let glass = Column::new(
            &[layer],
            Skin { albedo: 1.0 - TAKES, emissivity: EMITS },
            Base::Room { air: start, film },
            start,
        );
        Self { glass, snow: KilogramsPerSquareMeter::new(0.0), tilt }
    }

    /// The cab's air at its inside, and whether the demister blows it there.
    pub fn set_cab(&mut self, air: Kelvin, demister: bool) {
        self.set_cab_heated(air, demister, WattsPerSquareMeter::new(0.0));
    }

    /// As [`Screen::set_cab`], with wires in the glass that give it `heat`: what the film brings in is `h (T_air − T)`, so heat put straight in is
    /// the same as air warmer by `q / h`.
    pub fn set_cab_heated(&mut self, air: Kelvin, demister: bool, heat: WattsPerSquareMeter) {
        let film = if demister { BLOWN } else { STILL };
        let air = Kelvin::new(air.value() + heat.value() / film).unwrap_or(air);
        self.glass.set_base(Base::Room { air, film: WattsPerSquareMeterKelvin::new(film) });
    }

    /// `dt` in the weather it `meets`.
    pub fn step(&mut self, meets: &Meets, dt: Seconds) {
        let (kind, rate) = meets.falls;
        let speed = meets.speed.value().abs();
        let frozen = matches!(kind, PrecipKind::DrySnow | PrecipKind::WetSnow);
        let lands = |falls: f64| {
            let tilt = self.tilt.value();
            rate.value().max(0.0) * (det::cos(tilt) + speed / falls * det::sin(tilt)).max(0.0) * dt.value()
        };
        let mass = KilogramsPerSquareMeter::new;
        match kind {
            PrecipKind::None => {}
            // Hail and ice pellets bounce off.
            PrecipKind::Hail | PrecipKind::Sleet => {}
            PrecipKind::DrySnow | PrecipKind::WetSnow => {
                let comes = SNOW_FALLS * det::cos(self.tilt.value()) + speed * det::sin(self.tilt.value());
                self.snow += mass(lands(SNOW_FALLS) / comes.max(1.0));
            }
            PrecipKind::Drizzle | PrecipKind::Rain | PrecipKind::FreezingRain => {
                self.glass.wet.water += mass(lands(RAIN_FALLS));
            }
        }
        // Snow on glass at freezing or over is as ice held to it, which melts by the heat that reaches it.
        if self.glass.surface().value() >= FREEZING && self.snow.value() > 0.0 {
            self.glass.wet.ice += core::mem::replace(&mut self.snow, mass(0.0));
        }
        let wind = MetersPerSecond::new(meets.around.wind.value().max(speed));
        let rain = if frozen { kn_units::KilogramsPerSquareMeterSecond::new(0.0) } else { meets.around.rain };
        self.glass.step(dt, &Surroundings { wind, rain, ..meets.around });
        let over = (self.glass.wet.water.value() - BEADS).max(0.0);
        let runs = RUNS / (1.0 + speed / STREAMS);
        self.glass.wet.water = mass(self.glass.wet.water.value() - over * (1.0 - det::exp(-dt.value() / runs)));
    }

    /// Its water, its ice, its hoarfrost and the snow on it.
    #[must_use]
    pub fn bears(&self) -> [KilogramsPerSquareMeter; 4] {
        [self.glass.wet.water, self.glass.wet.ice, self.glass.wet.frost, self.snow]
    }

    /// Its outside's temperature.
    #[must_use]
    pub fn temperature(&self) -> Kelvin {
        self.glass.surface()
    }

    /// The share of the view through it that is clear, 0 to 1.
    #[must_use]
    pub fn clear(&self) -> f64 {
        let [water, ice, frost, snow] = self.bears().map(KilogramsPerSquareMeter::value);
        let beads = 3.0 * (water / WATER + ice / ICE) / BEAD;
        let grains = 3.0 * (frost + snow) / (ICE * GRAIN);
        det::exp(-beads - grains)
    }

    /// Snow that comes onto it from somewhere else: off a cab's roof as that slides forward over the bonnet, or thrown up by
    /// another vehicle.
    pub fn covers(&mut self, snow: KilogramsPerSquareMeter) {
        self.snow += KilogramsPerSquareMeter::new(det::max(snow.value(), 0.0));
    }

    /// A blade passes: the water and up to [`SWEEPS`] of loose snow go, all but `leaves` of the water, kg/m²; ice, frost and a
    /// heap of snow deeper than a blade can push stay, for a blade slides over them.
    pub fn wipe(&mut self, leaves: KilogramsPerSquareMeter) {
        if self.snow.value() <= SWEEPS.value() {
            self.snow = KilogramsPerSquareMeter::new(0.0);
        }
        if self.glass.wet.water.value() > leaves.value() {
            self.glass.wet.water = leaves;
        }
    }

    /// `spray` of washer fluid lands on it: as water, for the blades to take off with what it has loosened.
    pub fn spray(&mut self, spray: KilogramsPerSquareMeter) {
        self.glass.wet.water += spray;
    }

    /// A scraper goes over it: the ice, the frost and the snow go.
    pub fn scrape(&mut self) {
        let none = KilogramsPerSquareMeter::new(0.0);
        (self.glass.wet.ice, self.glass.wet.frost, self.snow) = (none, none, none);
    }
}

#[cfg(test)]
mod tests;
