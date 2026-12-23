//! The International Standard Atmosphere (ISO 2533:1975, the US Standard Atmosphere 1976 below 32 km;
//! `air-water-atmosphere.md` §1), and the same atmosphere under a weather's sea-level offsets (§1.2).
//!
//! Geometric height `h` above mean sea level becomes geopotential height `H = r_E h / (r_E + h)` (ISO 2533 §2.4,
//! `r_E` = 6 356 766 m). In each layer the temperature is linear in `H` and the pressure follows from the hydrostatic
//! equation and the ideal gas exactly: `p = p_b (T / T_b)^(−g₀ / (R L))` where the lapse rate `L` is not zero,
//! `p = p_b exp(−g₀ ΔH / (R T_b))` where it is (ISO 2533 eq. 12 and 13).
//!
//! Above 32 km the air stays at 32 km's temperature, isothermal, so pressure and density fall away exponentially to
//! a floor of 1e-6 kg/m³ (§7.2); below sea level the troposphere's law goes on down (a mine or a basin).

use kn_units::{DeltaKelvin, Kelvin, KilogramsPerCubicMeter, Meters, MetersPerSecond, Pascals};

/// Standard gravity, `g₀` (ISO 2533 Table 1).
pub const G0: f64 = 9.806_65;
/// The specific gas constant of dry air, `R = R* / M₀` (ISO 2533 Table 1), J/(kg·K).
pub const R_DRY: f64 = 287.052_87;
/// Dry air's ratio of specific heats, `κ` (ISO 2533 Table 1).
pub const GAMMA: f64 = 1.4;
/// The Earth's radius for geopotential height (ISO 2533 §2.4), m.
pub const EARTH_RADIUS: f64 = 6_356_766.0;
/// Sea-level standard temperature (ISO 2533 Table 1), K.
pub const T0: f64 = 288.15;
/// Sea-level standard pressure (ISO 2533 Table 1), Pa.
pub const P0: f64 = 101_325.0;
/// The density the thinnest air keeps (§7.2), kg/m³.
pub const DENSITY_FLOOR: f64 = 1e-6;

/// The layers' bases above the troposphere and their lapse rates (ISO 2533 Table 4): geopotential height (m) and
/// `L` (K/m). The troposphere, from the surface, is the weather's (`SurfaceWeather`).
const LAYERS: [(f64, f64); 3] = [(11_000.0, 0.0), (20_000.0, 0.001), (32_000.0, 0.0)];
/// The troposphere's standard lapse rate (ISO 2533 Table 4), K/m.
const TROPOSPHERE_LAPSE: f64 = -0.0065;
/// The tropopause's geopotential height, m.
const TROPOPAUSE: f64 = 11_000.0;

/// The air's state at a height: temperature, pressure, the dry air's density and speed of sound.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Isa {
    /// Static temperature.
    pub temperature: Kelvin,
    /// Static pressure.
    pub pressure: Pascals,
    /// Dry air's density, `p / (R T)`, never below [`DENSITY_FLOOR`].
    pub density: KilogramsPerCubicMeter,
    /// Dry air's speed of sound, `√(κ R T)`.
    pub speed_of_sound: MetersPerSecond,
}

/// A weather's offsets at sea level (`air-water-atmosphere.md` §1.2): the pressure reduced to sea level (QNH) less
/// the standard 101 325 Pa, and the sea-level temperature less 288.15 K. The temperature offset tapers linearly to
/// nothing at the tropopause, `w = clamp(1 − H / 11 000, 0, 1)`, so the stratosphere stays standard.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SurfaceWeather {
    /// QNH less 101 325 Pa.
    pub pressure_offset: Pascals,
    /// The sea-level temperature less 288.15 K.
    pub temperature_offset: DeltaKelvin,
    /// Cold air lying on the ground.
    pub inversion: Inversion,
}

/// Cold air under warmer (§1.2): `colder` at its `base` than the column above would have it, and less so up to its `top`, where it is none. The pressure under it is the hydrostatic law's in
/// its own lapse.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Inversion {
    /// The geopotential heights of its bottom and its top.
    pub span: [Meters; 2],
    /// How much colder it is at its base, a negative step.
    pub colder: DeltaKelvin,
}

impl Inversion {
    /// None.
    pub const NONE: Self = Self { span: [Meters::ZERO; 2], colder: DeltaKelvin::ZERO };
}

impl SurfaceWeather {
    /// The standard day: no offsets.
    pub const STANDARD: Self =
        Self { pressure_offset: Pascals::ZERO, temperature_offset: DeltaKelvin::ZERO, inversion: Inversion::NONE };
}

/// Geopotential height from geometric height above mean sea level, `H = r_E h / (r_E + h)` (ISO 2533 §2.4).
#[must_use]
pub fn geopotential(height: Meters) -> Meters {
    let h = height.value();
    Meters::new(EARTH_RADIUS * h / (EARTH_RADIUS + h))
}

/// The standard atmosphere at a geometric height above mean sea level under `weather` (ISO 2533; §1.2's offsets).
#[must_use]
pub fn standard(height: Meters, weather: SurfaceWeather) -> Isa {
    at_geopotential(geopotential(height).value(), weather)
}

/// The atmosphere at geopotential height `big_h` (m).
#[must_use]
pub fn at_geopotential(big_h: f64, weather: SurfaceWeather) -> Isa {
    let t_sl = T0 + weather.temperature_offset.value();
    let p_sl = kn_math::det::max(P0 + weather.pressure_offset.value(), 1.0);
    // The troposphere's temperature runs from the weather's sea level to the standard tropopause, linear in `H`, so
    // its pressure is the gradient layer's law exactly with that lapse rate.
    let lapse = TROPOSPHERE_LAPSE + (T0 - t_sl) / TROPOPAUSE;
    let [base, top] = weather.inversion.span.map(Meters::value);
    let (colder, deep) = (weather.inversion.colder.value(), top - base);
    if colder != 0.0 && deep > 0.0 && big_h < top && top < TROPOPAUSE {
        // Down through it from its top, and under its base in the open air's lapse.
        let inside = lapse - colder / deep;
        let (t, p) = layer(t_sl, p_sl, lapse, top);
        let (t, p) = layer(t, p, inside, kn_math::det::max(big_h, base) - top);
        let (t, p) = layer(t, p, lapse, kn_math::det::min(big_h - base, 0.0));
        return state(t, p);
    }
    let (mut t_b, mut p_b, mut h_b, mut l) = (t_sl, p_sl, 0.0, lapse);
    for (base, next) in LAYERS {
        if big_h < base {
            break;
        }
        let (t, p) = layer(t_b, p_b, l, base - h_b);
        (t_b, p_b, h_b, l) = (t, p, base, next);
    }
    let (t, p) = layer(t_b, p_b, l, big_h - h_b);
    state(t, p)
}

/// The density altitude of air of `density`: the geopotential height where the standard atmosphere is as thin (§1.2). What a
/// wing, a propeller and an engine without a turbocharger feel of a height, a hot day and damp air at once.
///
/// In a layer whose temperature changes `ρ/ρ_b = (T/T_b)^(−g₀/(R L) − 1)`; in an isothermal one `ρ/ρ_b = exp(−g₀ ΔH/(R T))`.
#[must_use]
pub fn density_altitude(density: KilogramsPerCubicMeter) -> Meters {
    let rho = kn_math::det::max(density.value(), DENSITY_FLOOR);
    let (mut h_b, mut l) = (0.0, TROPOSPHERE_LAPSE);
    for (base, next) in LAYERS {
        if rho > at_geopotential(base, SurfaceWeather::STANDARD).density.value() {
            break;
        }
        (h_b, l) = (base, next);
    }
    let below = at_geopotential(h_b, SurfaceWeather::STANDARD);
    let (t, share) = (below.temperature.value(), rho / below.density.value());
    let dh = if l == 0.0 {
        -kn_math::det::ln(share) * R_DRY * t / G0
    } else {
        t / l * (kn_math::det::pow(share, -1.0 / (G0 / (R_DRY * l) + 1.0)) - 1.0)
    };
    Meters::new(h_b + dh)
}

/// A layer's temperature and pressure `dh` above its base at `t_b`, `p_b`, lapse rate `l` (ISO 2533 eq. 12, 13).
fn layer(t_b: f64, p_b: f64, l: f64, dh: f64) -> (f64, f64) {
    if l == 0.0 {
        return (t_b, p_b * kn_math::det::exp(-G0 * dh / (R_DRY * t_b)));
    }
    // A temperature is kept above 1 K, so a sub-sea-level depth or an absurd height never makes it non-finite.
    let t = kn_math::det::max(t_b + l * dh, 1.0);
    (t, p_b * kn_math::det::pow(t / t_b, -G0 / (R_DRY * l)))
}

/// The state from a temperature and a pressure, dry.
fn state(t: f64, p: f64) -> Isa {
    let density = kn_math::det::max(p / (R_DRY * t), DENSITY_FLOOR);
    Isa {
        temperature: Kelvin::ABSOLUTE_ZERO.saturating_add(DeltaKelvin::new(t)),
        pressure: Pascals::new(kn_math::det::max(p, 0.0)),
        density: KilogramsPerCubicMeter::new(density),
        speed_of_sound: MetersPerSecond::new(kn_math::det::sqrt(GAMMA * R_DRY * t)),
    }
}

#[cfg(test)]
mod tests;
