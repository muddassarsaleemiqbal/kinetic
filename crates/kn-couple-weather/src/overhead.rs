//! Glaze on overhead lines (`weather-precip.md` §2.4): freezing rain grows ice round a conductor, its weight and the wind
//! on it pull the span down, and past its strength it parts.
//!
//! - **Ice** grows by Jones's freezing-rain model (`kn_weather_surface::wire_glaze`) and melts by the conductor's own heat,
//!   `I² R`, and the air's once that is above freezing, `h π D (T − 0 °C)` with Žukauskas's `Nu = 0.26 Re^0.6 Pr^0.37` for a
//!   cylinder across the wind (Incropera & DeWitt 2011, eq. 7.53).
//! - **The span** hangs as a parabola under its weight and the wind across it, `F = ½ ρ v² (d + 2t)` with a drag
//!   coefficient of 1.0 (EN 50341-1, 4.4.1.1). Its tension follows from the one it was strung at by the elastic and thermal
//!   change of length and any slack `s`, `H² (H − H₀ + E A w₀² L² / (24 H₀²) + E A (α ΔT + s / L)) = E A w² L² / 24` (Kiessling, Nefzger, Nolasco &
//!   Kaintzyk, *Overhead Power Lines*, Springer 2003, ch. 14), and its sag is `w L² / (8 H)`.
//! - **It parts** where the tension passes the conductor's rated strength less what the span's joints and years have taken off
//!   it, a share of up to a fifth that is each span's own (an estimate).
//!
//! The poles it hangs from break too ([`crate::pole`]). Left out: ice that slides off as it melts, conductors that gallop and creep
//! in the aluminium.

use kn_math::det;
use kn_units::{
    Amps, JoulesPerKilogram, Kelvin, KilogramsPerMeter, Meters, MetersPerSecond, Newtons, Ohms, Pascals, Seconds,
    SquareMeters,
};
use kn_weather_surface::ice::wire_glaze;
use kn_weather_synoptic::{PrecipKind, Sample};

/// Glaze's density in Jones's model, kg/m³, and ice's latent heat of fusion.
const GLAZE: f64 = 900.0;
const FUSION: JoulesPerKilogram = JoulesPerKilogram::new(3.34e5);
/// Standard gravity, m/s².
const G: f64 = 9.806_65;
/// The temperature a line is strung at, K.
const STRUNG: f64 = 288.15;
/// Water freezes at this, K.
const FREEZING: f64 = 273.15;
/// Air just above freezing: density, kg/m³, viscosity, Pa·s, conductivity, W/(m·K), and Prandtl number.
const AIR: (f64, f64, f64, f64) = (1.29, 1.72e-5, 0.0243, 0.71);
/// The least wind a line's own warmth stirs up, m/s.
const STIRRED: f64 = 0.5;
/// The largest share of its strength a span has lost, and the golden ratio's fraction, which spreads the shares evenly.
const LOST: f64 = 0.2;
const GOLDEN: f64 = 0.618_033_988_749_895;

/// A bare overhead conductor.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Conductor {
    /// Its outside diameter.
    pub diameter: Meters,
    /// Its mass per metre.
    pub mass: KilogramsPerMeter,
    /// Its metal's cross-section.
    pub area: SquareMeters,
    /// Its modulus of elasticity as stranded.
    pub modulus: Pascals,
    /// Its coefficient of thermal expansion, 1/K.
    pub expansion: f64,
    /// Its rated breaking load.
    pub strength: Newtons,
    /// The resistance of a metre of it.
    pub resistance: Ohms,
}

impl Conductor {
    /// The steel-cored aluminium conductor British 11 kV wood-pole lines are strung with, code name Rabbit, six
    /// aluminium wires round one of steel, 3.35 mm each (BS 215-2).
    pub const RABBIT: Self = Self {
        diameter: Meters::new(10.05e-3),
        mass: KilogramsPerMeter::new(0.214),
        area: SquareMeters::new(61.7e-6),
        modulus: Pascals::new(80.0e9),
        expansion: 19.3e-6,
        strength: Newtons::new(18_350.0),
        resistance: Ohms::new(0.5426e-3),
    };
}

/// One span of a conductor between its poles, and the ice on it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Overhead {
    /// The conductor.
    pub conductor: Conductor,
    /// The span.
    pub length: Meters,
    /// The tension it was strung at, bare in still air at 15 °C.
    pub strung: Newtons,
    /// The ice round it, its radial thickness.
    pub glaze: Meters,
    /// Whether it has parted and lies on the ground.
    pub down: bool,
}

impl Overhead {
    /// A bare span of `length`, strung at a fifth of the conductor's strength.
    #[must_use]
    pub fn new(conductor: Conductor, length: Meters) -> Self {
        Self { conductor, length, strung: conductor.strength * 0.2, glaze: Meters::ZERO, down: false }
    }

    /// The ice on a metre of it.
    #[must_use]
    pub fn ice(&self) -> KilogramsPerMeter {
        let (d, t) = (self.conductor.diameter.value(), self.glaze.value());
        KilogramsPerMeter::new(core::f64::consts::PI * t * (d + t) * GLAZE)
    }

    /// The load on a metre of it in `wind` across it, N/m: its weight and its ice's, and the wind.
    pub(crate) fn load(&self, wind: MetersPerSecond) -> f64 {
        let across = self.conductor.diameter.value() + 2.0 * self.glaze.value();
        let blown = 0.5 * AIR.0 * wind.value() * wind.value() * across;
        det::hypot((self.conductor.mass + self.ice()).value() * G, blown)
    }

    /// How wide the wind finds it, ice and all.
    #[must_use]
    pub fn width(&self) -> Meters {
        Meters::new(self.conductor.diameter.value() + 2.0 * self.glaze.value())
    }

    /// Its tension at `temperature` in `wind` across it.
    #[must_use]
    pub fn tension(&self, temperature: Kelvin, wind: MetersPerSecond) -> Newtons {
        self.pull(temperature, wind, Meters::ZERO)
    }

    /// Its tension with its ends `slack` nearer each other than it was strung, or further apart below zero.
    #[must_use]
    pub fn pull(&self, temperature: Kelvin, wind: MetersPerSecond, slack: Meters) -> Newtons {
        let c = &self.conductor;
        let stiff = c.modulus.value() * c.area.value();
        let strung = det::max(self.strung.value(), 1.0);
        let reach = |w: f64| stiff * w * w * self.length.value() * self.length.value() / 24.0;
        let k = reach(c.mass.value() * G) / (strung * strung) - strung
            + stiff
                * (c.expansion * (temperature.value() - STRUNG) + slack.value() / det::max(self.length.value(), 1.0));
        let pull = reach(self.load(wind));
        // H³ + k H² = pull has one positive root; Newton's steps from above it fall to it.
        let mut h = det::max(-k, 0.0) + det::pow(pull, 1.0 / 3.0);
        for _ in 0..24 {
            h -= (h * h * (h + k) - pull) / (h * (3.0 * h + 2.0 * k));
        }
        Newtons::new(h)
    }

    /// How far its middle hangs under its ends at `temperature` in `wind` across it.
    #[must_use]
    pub fn sag(&self, temperature: Kelvin, wind: MetersPerSecond) -> Meters {
        let length = self.length.value();
        Meters::new(self.load(wind) * length * length / (8.0 * self.tension(temperature, wind).value()))
    }

    /// `dt` passes in the weather `sample` with `load` through it; `number` picks the span's own share of lost
    /// strength. Whether it parts now; a bare one never does, in any wind the weather has.
    pub fn stand(&mut self, number: u32, sample: &Sample, load: Amps, dt: Seconds) -> bool {
        if self.down {
            return false;
        }
        let wind = sample.wind.speed();
        let warm = sample.temperature.value() - FREEZING;
        if warm <= 0.0 && sample.kind == PrecipKind::FreezingRain {
            self.glaze += wire_glaze(sample.rate, wind, dt);
        }
        if self.glaze.value() <= 0.0 {
            return false;
        }
        self.thaw(warm, wind, load, dt);
        let share = f64::from(number) * GOLDEN;
        let holds = 1.0 - LOST * (share - share.floor());
        self.down = self.tension(sample.temperature, wind).value() > holds * self.conductor.strength.value();
        self.down
    }

    /// Melts ice by the conductor's heat and the air's, `warm` K over freezing.
    fn thaw(&mut self, warm: f64, wind: MetersPerSecond, load: Amps, dt: Seconds) {
        let across = self.conductor.diameter.value() + 2.0 * self.glaze.value();
        let (density, viscosity, conductivity, prandtl) = AIR;
        let reynolds = density * det::max(wind.value(), STIRRED) * across / viscosity;
        let nusselt = 0.26 * det::pow(reynolds, 0.6) * det::pow(prandtl, 0.37);
        let air = core::f64::consts::PI * nusselt * conductivity * warm;
        let heat = load.value() * load.value() * self.conductor.resistance.value() + air;
        if heat > 0.0 {
            let left = det::max(self.ice().value() - heat * dt.value() / FUSION.value(), 0.0);
            let half = 0.5 * self.conductor.diameter.value();
            let round = left / (core::f64::consts::PI * GLAZE);
            self.glaze = Meters::new(det::sqrt(half * half + round) - half);
        }
    }
}

#[cfg(test)]
mod tests;
