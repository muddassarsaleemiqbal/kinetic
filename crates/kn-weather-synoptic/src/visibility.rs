//! How far one can see (`weather-synoptic.md` §4): the meteorological optical range by Koschmieder's law at the 5 %
//! contrast threshold, V = −ln 0.05 / β (WMO No. 8, Part I, ch. 9), from the extinction of clean air, rain, snow and
//! fog added together.

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, KilogramsPerSquareMeterSecond, Meters, PerMeter};

/// −ln 0.05: the optical depth at which a black object fades to the 5 % contrast threshold.
pub const THRESHOLD: f64 = 2.995_732_273_553_991;

/// Clean air's extinction, about 60 km of visibility.
pub const CLEAN_AIR: PerMeter = PerMeter::new(1.2e-5);

/// A clean countryside's dust and salts, dry, 1/m, and how they swell with the damp: `σ = a (1 − RH)^(−γ)`, `γ` 0.6 for a moderately hygroscopic
/// aerosol (G. Hänel, *Adv. Geophys.* 19, 1976; its one-parameter form in *Atmos. Chem. Phys.* 21, 13031, 2021). `a` is the design's 3 to 8 km at 98 %.
const DRY_HAZE: f64 = 4.8e-5;
const SWELLS: f64 = 0.6;
/// The dampest air a haze is reckoned in: past it, it is fog's.
const DAMPEST: f64 = 0.98;

/// Marshall & Palmer's (1948) intercept N₀, 1/m⁴, and slope coefficient Λ = 4100 R^−0.21, 1/m with R in mm/h.
const MARSHALL_PALMER: (f64, f64) = (8.0e6, 4_100.0);

/// mm/h per kg/(m²·s).
const MILLIMETRES_AN_HOUR: f64 = 3_600.0;

/// The range at which a total extinction `extinction` leaves 5 % contrast; endless in perfectly clear air.
#[must_use]
pub fn range(extinction: PerMeter) -> Meters {
    let beta = extinction.value();
    Meters::new(if beta > 0.0 { THRESHOLD / beta } else { f64::INFINITY })
}

/// The haze's extinction in air of relative humidity `humidity`, 0 to 1.
#[must_use]
pub fn haze(humidity: f64) -> PerMeter {
    PerMeter::new(DRY_HAZE * det::pow(1.0 - det::clamp(humidity, 0.0, DAMPEST), -SWELLS))
}

/// Rain's extinction at `rate` with Marshall–Palmer drops in the geometric-optics limit (Q_ext = 2): β = π N₀ / Λ³,
/// 3.647e-4 R^0.63 1/m with R in mm/h.
#[must_use]
pub fn rain(rate: KilogramsPerSquareMeterSecond) -> PerMeter {
    let r = (rate.value() * MILLIMETRES_AN_HOUR).max(0.0);
    let (n0, slope) = MARSHALL_PALMER;
    let lambda = slope * det::pow(r, -0.21);
    PerMeter::new(if r > 0.0 { core::f64::consts::PI * n0 / (lambda * lambda * lambda) } else { 0.0 })
}

/// Snowfall's extinction at a liquid-equivalent `rate`: β = 1.9e-3 R^0.75 1/m with R in mm/h (Rasmussen et al. 1999,
/// *J. Appl. Meteor.* 38(10)).
#[must_use]
pub fn snow(rate: KilogramsPerSquareMeterSecond) -> PerMeter {
    let r = (rate.value() * MILLIMETRES_AN_HOUR).max(0.0);
    PerMeter::new(1.9e-3 * det::pow(r, 0.75))
}

/// Fog's extinction at liquid water content `water`: β = 144.7 W^0.88 1/km with W in g/m³ (Kunkel 1984, *J. Climate
/// Appl. Meteor.* 23(1)).
#[must_use]
pub fn fog(water: KilogramsPerCubicMeter) -> PerMeter {
    let grams = (water.value() * 1_000.0).max(0.0);
    PerMeter::new(0.144_7 * det::pow(grams, 0.88))
}
