//! The water in a cab's air and on the inside of its glass (`weather-radiation.md` §3.3; `look-machines-people.md` §2, "mist comes from the cab's real air,
//! humidity and glass temperature").
//!
//! The air holds what its people breathe and sweat out until fresh air carries it off, and settles it on glass under its dew point as fast as that
//! glass takes heat from it, by the analogy of heat and mass transfer (`g = h / (c_p Le^⅔)`; Incropera & DeWitt 2011, §6.7.1). Glass over the dew point gives
//! it back. Below freezing it is frost, held to the ice's lower vapour pressure.

use kn_math::det;
use kn_units::{Kelvin, Pascals, Seconds, Watts};
use kn_weather_radiation::moist::{saturation, saturation_ice, specific};

/// Air's density, kg/m³, heat, J/(kg·K), and pressure, Pa.
const DENSITY: f64 = 1.2;
const HEAT: f64 = 1_005.0;
const PRESSURE: Pascals = Pascals::new(101_325.0);
/// `Le^⅔` of vapour in air: `(2.25 / 2.56)^⅔`.
const LEWIS: f64 = 0.92;
/// What a seated driver breathes and sweats out, W of latent heat (ASHRAE Handbook, *Fundamentals*, ch. 18: seated, very light work), and what a
/// kilogram of vapour gives as it settles, J.
const BREATH: f64 = 45.0;
const LATENT: f64 = 2.5e6;
const FREEZING: f64 = 273.15;
/// A fine mist's drops, m: an estimate; and water's density, kg/m³.
const DROP: f64 = 30e-6;
const WATER: f64 = 1_000.0;

/// How often a shut cab's air changes by itself with `past` m/s of wind past it, 1/s: under once an hour standing and up to 6.6 times at 72 mph, in a
/// straight line with speed (W. Ott, N. Klepeis and P. Switzer, "Air change rates of motor vehicles and in-vehicle pollutant concentrations from secondhand smoke",
/// *Journal of Exposure Science and Environmental Epidemiology* 18, 2008).
pub(super) fn leaks(past: f64) -> f64 {
    (1.0 + 5.6 * past.max(0.0) / 32.2) / 3_600.0
}

/// The room it is in.
pub(super) struct Room {
    /// Its air, m³.
    pub volume: f64,
    /// Its glass's temperature.
    pub glass: Kelvin,
    /// How freely that glass takes heat from the air, W/K, and its area, m².
    pub film: f64,
    pub area: f64,
}

/// The water in a cab.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Damp {
    /// What its air holds, kg/kg; what comes in first sets it.
    pub held: f64,
    /// The mist on its glass, kg/m².
    pub mist: f64,
}

impl Damp {
    /// `dt` with `fresh` m³/s of air coming in with its vapour, and `people` breathing. Gives the heat the mist leaves on the glass.
    pub fn step(&mut self, room: &Room, (fresh, vapour): (f64, Pascals), people: u8, dt: Seconds) -> Watts {
        let dt = dt.value();
        if dt <= 0.0 {
            return Watts::new(0.0);
        }
        let holds = DENSITY * room.volume;
        let outside = specific(vapour, PRESSURE);
        let start = if self.held > 0.0 { self.held } else { outside };
        let breath = BREATH * f64::from(people) / LATENT;
        let ice = room.glass.value() < FREEZING;
        let at_glass = specific(if ice { saturation_ice(room.glass) } else { saturation(room.glass) }, PRESSURE);
        let lies = self.mist * room.area;
        // The mean and the end of `dt` of air that `comes` in, kg/s, with `brings` in it, kg/s, solved exactly.
        let runs = |comes: f64, brings: f64| {
            let k = comes * dt / holds;
            if k < 1e-9 {
                return (start + 0.5 * brings * dt / holds, start + brings * dt / holds);
            }
            let to = brings / comes;
            let left = det::exp(-k);
            (to + (start - to) * (1.0 - left) / k, to + (start - to) * left)
        };
        let air = DENSITY * fresh;
        let takes = if start > at_glass || lies > 0.0 { room.film / (HEAT * LEWIS) } else { 0.0 };
        let (mean, end) = runs(air + takes, air * outside + breath + takes * at_glass);
        let settles = takes * (mean - at_glass) * dt;
        let (end, settles) = if lies + settles >= 0.0 {
            (end, settles)
        } else {
            // The last of it goes: all of it into the air.
            (runs(air, air * outside + breath + lies / dt).1, -lies)
        };
        self.held = end;
        self.mist = (lies + settles) / room.area;
        Watts::new(LATENT * settles / dt)
    }

    /// Its air's relative humidity at `air`.
    pub fn humidity(&self, air: Kelvin) -> f64 {
        let vapour = self.held * PRESSURE.value() / (0.622 + 0.378 * self.held);
        (vapour / saturation(air).value()).clamp(0.0, 1.0)
    }

    /// The share of the view through its glass's mist that is clear: half-spheres `D` across cover `3 m / (ρ D)` of the glass, strewn at random.
    pub fn clear(&self) -> f64 {
        det::exp(-3.0 * self.mist / (WATER * DROP))
    }
}
