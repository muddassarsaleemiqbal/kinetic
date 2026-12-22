//! How fast the air itself rusts steel, and so its class: ISO 9223:2012's dose-response function of the air's
//! temperature and humidity, its sulphur dioxide and its airborne salt (`damage-wear-wear-faults.md` §3.1).
//!
//! `r = 1.77 P_d^0.52 e^(0.020 RH + f) + 0.102 S_d^0.62 e^(0.033 RH + 0.040 T)`, in µm a year with `RH` in per cent, `T`
//! in °C, the depositions in mg/(m²·d) and `f = 0.150 (T − 10)` up to 10 °C, `−0.054 (T − 10)` above it. The standard
//! gives it for a year's means; here it reads the hour at hand, and the hours add up by equivalent age.

use kn_math::det;
use kn_units::{Kelvin, KilogramsPerSquareMeterSecond, Meters};

use crate::class::Class;

/// 0 °C, K.
const FREEZING: f64 = 273.15;
/// 1 kg/(m²·s) in mg/(m²·d).
const DAILY: f64 = 1e6 * 86_400.0;
/// The bands of ISO 9223:2012 table 2, µm of carbon steel in the first year: C1 to C5 end here.
const BANDS: [(f64, Class); 5] =
    [(1.3, Class::C1), (25.0, Class::C2), (50.0, Class::C3), (80.0, Class::C4), (200.0, Class::C5)];

/// A town's or a work site's sulphur dioxide, 8.6 mg/(m²·d): ISO 9223's P1 (4 to 24), at which wet air at 10 °C takes the
/// 40 µm a year the design gives rain and wet inland air.
pub const TOWN: KilogramsPerSquareMeterSecond = KilogramsPerSquareMeterSecond::new(8.6 / DAILY);

/// What the air brings to a surface.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Air {
    /// Its temperature.
    pub temperature: Kelvin,
    /// Its relative humidity at the surface, 0 to 1: 1 where water lies on it.
    pub humidity: f64,
    /// The sulphur dioxide that settles out of it.
    pub sulphur: KilogramsPerSquareMeterSecond,
    /// The chloride that settles out of it.
    pub salt: KilogramsPerSquareMeterSecond,
}

impl Air {
    /// Bare carbon steel's loss in a first year of this air.
    #[must_use]
    pub fn steel_rate(&self) -> Meters {
        let warm = self.temperature.value() - FREEZING;
        let damp = 100.0 * det::clamp(self.humidity, 0.0, 1.0);
        let slope = if warm <= 10.0 { 0.150 } else { -0.054 };
        let daily = |flux: KilogramsPerSquareMeterSecond| (flux.value() * DAILY).max(0.0);
        let sulphur = 1.77 * det::pow(daily(self.sulphur), 0.52) * det::exp(0.020 * damp + slope * (warm - 10.0));
        let salt = 0.102 * det::pow(daily(self.salt), 0.62) * det::exp(0.033 * damp + 0.040 * warm);
        Meters::new((sulphur + salt) * 1e-6)
    }

    /// Its class, by ISO 9223's bands for that loss.
    #[must_use]
    pub fn class(&self) -> Class {
        let rate = self.steel_rate().value() * 1e6;
        BANDS.iter().find(|(most, _)| rate <= *most).map_or(Class::CX, |(_, class)| *class)
    }
}

#[cfg(test)]
mod tests;
