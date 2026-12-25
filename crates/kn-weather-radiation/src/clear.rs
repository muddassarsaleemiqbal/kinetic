//! Clear-sky sunlight (`weather-radiation.md` §2.2): Ineichen & Perez (2002), *Solar Energy* 73(3), 151–157.

use kn_math::det;
use kn_units::{Kelvin, Meters, Pascals, Radians, WattsPerSquareMeter};

use crate::moist::vapour;

/// The air mass past which the bright ring round a low sun is held at what it adds there, that of a sun 5° up. The term that adds it, exp(0.01 m^1.8), outgrows the air's own dimming lower down, and in clear
/// air would double the light in the last minutes before sunset (an estimate; so held, in ordinary air the light of a sun 3° to 5° up is what Kasten & Czeplak (1980) measured, within 12 W/m²).
const RING: f64 = 10.4;

/// Sunlight at a point: global on the horizontal, direct on a surface facing the sun, and diffuse from the sky on the
/// horizontal.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Irradiance {
    /// Global horizontal irradiance.
    pub global: WattsPerSquareMeter,
    /// Direct normal irradiance.
    pub direct: WattsPerSquareMeter,
    /// Diffuse horizontal irradiance.
    pub diffuse: WattsPerSquareMeter,
}

/// The Linke turbidity of clear air at `pressure`, `temperature` and `humidity` (0 to 1), whose haze takes `haze` of green light on its way straight down (the optical depth of its
/// aerosol at 550 nm): Ineichen, "Conversion function between the Linke turbidity and the atmospheric water vapor and aerosol content", *Solar Energy* 82, 2008. The water in the
/// whole column goes by that at the ground (Gueymard, *Solar Energy* 53, 1994).
#[must_use]
pub fn linke(pressure: Pascals, temperature: Kelvin, humidity: f64, haze: f64) -> f64 {
    let t = temperature.value().max(150.0) / 273.15;
    // Gueymard's: how high the water would stand were it all as at the ground, km, and its density there, g/m³.
    let high = 0.497_6 + 1.526_5 * t + det::exp(13.689_7 * t - 14.918_8 * t * t * t);
    let dense = vapour(temperature, humidity).value() / (461.5 * temperature.value().max(150.0)) * 1e3;
    // In cm of water.
    let water = (0.1 * high * dense).max(0.2);
    let p = 101_325.0 / pressure.value().max(1e4);
    3.91 * det::exp(0.689 * p) * haze.max(0.0) + 0.376 * det::ln(water) + 2.0 + 0.54 * p - 0.5 * p * p
        + 0.16 * p * p * p
}

/// The haze over temperate farmland (the aerosol's optical depth at 550 nm) at `season`, from −1 in midwinter to 1 in midsummer: 0.08 to 0.2 (estimates, for what Europe's sun photometers give).
#[must_use]
pub fn haze_of(season: f64) -> f64 {
    0.14 + 0.06 * season.clamp(-1.0, 1.0)
}

/// The clear-sky sunlight at zenith angle `zenith` through air mass `air_mass` (pressure-corrected), at `elevation`
/// above the sea, under Linke turbidity `linke`, with `above` the sunlight above the air. Dark when there is no air
/// mass (the sun is down).
#[must_use]
pub fn clear_sky(
    zenith: Radians,
    air_mass: Option<f64>,
    elevation: Meters,
    linke: f64,
    above: WattsPerSquareMeter,
) -> Irradiance {
    let Some(m) = air_mass else { return Irradiance::default() };
    let h = elevation.value();
    let (fh1, fh2) = (det::exp(-h / 8_000.0), det::exp(-h / 1_250.0));
    let (cg1, cg2) = (5.09e-5 * h + 0.868, 3.92e-5 * h + 0.038_7);
    let cos_zenith = det::cos(zenith.value()).max(0.0);
    let global = cg1
        * above.value()
        * cos_zenith
        * det::exp(-cg2 * m * (fh1 + fh2 * (linke - 1.0)))
        * det::exp(0.01 * det::pow(m.min(RING), 1.8));
    let b = 0.664 + 0.163 / fh1;
    let direct = b * above.value() * det::exp(-0.09 * m * (linke - 1.0));
    Irradiance {
        global: WattsPerSquareMeter::new(global),
        direct: WattsPerSquareMeter::new(direct),
        diffuse: WattsPerSquareMeter::new((global - direct * cos_zenith).max(0.0)),
    }
}
