//! Glaze on anything long and thin out in freezing rain (`weather-precip.md` §2.4): a wire, a mast's bars, a crane's boom.
//!
//! It grows by Jones's model (`kn_weather_surface::wire_glaze`), by which the radial thickness does not depend on how thick the wire is, and
//! melts by the heat of the air over freezing, `h π D (T − 0 °C)` with Žukauskas's `Nu = 0.26 Re^0.6 Pr^0.37` for a cylinder across
//! the wind (Incropera & DeWitt 2011, eq. 7.53), and by what the thing itself gives. Left out: ice that slides off as it melts, and rime.

use kn_math::det;
use kn_units::{KilogramsPerMeter, Meters, MetersPerSecond, Seconds};
use kn_weather_surface::ice::wire_glaze;
use kn_weather_synoptic::{PrecipKind, Sample};

/// Glaze's density in Jones's model, kg/m³, and ice's latent heat of fusion, J/kg.
pub(crate) const GLAZE: f64 = 900.0;
const FUSION: f64 = 3.34e5;
const FREEZING: f64 = 273.15;
/// Air just above freezing: density, kg/m³, viscosity, Pa·s, conductivity, W/(m·K), and Prandtl number.
pub(crate) const AIR: (f64, f64, f64, f64) = (1.29, 1.72e-5, 0.0243, 0.71);
/// The least wind a line's own warmth stirs up, m/s.
const STIRRED: f64 = 0.5;

/// What glaze `thick` weighs on a metre of a bar `diameter` across.
#[must_use]
pub fn weighs(diameter: Meters, thick: Meters) -> KilogramsPerMeter {
    let (d, t) = (diameter.value(), thick.value());
    KilogramsPerMeter::new(core::f64::consts::PI * t * (d + t) * GLAZE)
}

/// What `dt` of `sample` with `wind` there adds to it: nothing but under freezing rain in frost.
#[must_use]
pub fn grows(sample: &Sample, wind: MetersPerSecond, dt: Seconds) -> Meters {
    if sample.temperature.value() <= FREEZING && sample.kind == PrecipKind::FreezingRain {
        wire_glaze(sample.rate, wind, dt)
    } else {
        Meters::ZERO
    }
}

/// The heat air `warm` K over freezing gives a metre of it, `across` wide with its ice, W/m.
#[must_use]
pub fn air(across: Meters, wind: MetersPerSecond, warm: f64) -> f64 {
    let (density, viscosity, conductivity, prandtl) = AIR;
    let reynolds = density * det::max(wind.value(), STIRRED) * across.value() / viscosity;
    let nusselt = 0.26 * det::pow(reynolds, 0.6) * det::pow(prandtl, 0.37);
    core::f64::consts::PI * nusselt * conductivity * warm
}

/// How thick glaze `thick` on a bar `diameter` across is after `heat` J a metre has gone into it.
#[must_use]
pub fn melted(diameter: Meters, thick: Meters, heat: f64) -> Meters {
    if heat <= 0.0 {
        return thick;
    }
    let left = det::max(weighs(diameter, thick).value() - heat / FUSION, 0.0);
    let half = 0.5 * diameter.value();
    let round = left / (core::f64::consts::PI * GLAZE);
    Meters::new(det::sqrt(half * half + round) - half)
}

/// `dt` of `sample` with `wind` there on bars `diameter` across that bear glaze `thick`: how thick it is then.
#[must_use]
pub fn stands(thick: Meters, diameter: Meters, sample: &Sample, wind: MetersPerSecond, dt: Seconds) -> Meters {
    let thick = thick + grows(sample, wind, dt);
    if thick.value() <= 0.0 {
        return Meters::ZERO;
    }
    let heat = air(diameter + thick + thick, wind, sample.temperature.value() - FREEZING);
    melted(diameter, thick, heat * dt.value())
}
