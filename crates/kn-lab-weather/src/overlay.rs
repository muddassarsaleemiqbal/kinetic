//! What the map's cells are coloured by (`V`), each colour picked in sRGB: the sea-level pressure in 4 hPa bands, the
//! temperature under the cloud, the ground's water, ice and snow, or the rain and the storms.

use kn_weather::ground::Cover;
use kn_weather_synoptic::{Ground, Sample};

/// The overlays.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Overlay {
    /// Low pressure blue, high red, an isobar each 4 hPa.
    #[default]
    Pressure,
    /// Cold blue to hot red, whitened by the cloud.
    Temperature,
    /// The road film's water blue, its ice cyan, the snow white.
    Ground,
    /// The rain's rate green to red, the storms magenta.
    Storms,
}

/// Half an isobar's width and half the width of its fading side, in parts of the 4 hPa between two.
const LINE: f64 = 0.08;
const EDGE: f64 = 0.06;

/// The sea's and the bare land's colours, sRGB.
const SEA: [f32; 3] = [0.06, 0.12, 0.26];
const LOW_LAND: [f32; 3] = [0.24, 0.32, 0.2];
const HIGH_LAND: [f32; 3] = [0.58, 0.56, 0.5];

impl Overlay {
    /// The next, round from the last to the first.
    pub(crate) const fn next(self) -> Self {
        match self {
            Self::Pressure => Self::Temperature,
            Self::Temperature => Self::Ground,
            Self::Ground => Self::Storms,
            Self::Storms => Self::Pressure,
        }
    }

    /// Its name on the panel.
    pub(crate) const fn name(self) -> &'static str {
        match self {
            Self::Pressure => "pressure, isobars each 4 hPa",
            Self::Temperature => "temperature under the cloud",
            Self::Ground => "water, ice and snow on the ground",
            Self::Storms => "rain and storms",
        }
    }

    /// A cell's colour, sRGB.
    pub(crate) fn colour(self, weather: &Sample, ground: &Ground, cover: &Cover) -> [f32; 3] {
        match self {
            Self::Pressure => pressure(weather.pressure.value() / 100.0),
            Self::Temperature => {
                let cloud = weather.cloud.iter().copied().fold(0.0, kn_math::det::max);
                mix(temperature(weather.temperature.value() - 273.15), [0.95, 0.95, 0.97], f32_of(0.6 * cloud))
            }
            Self::Ground => wet(land(ground), cover),
            Self::Storms => storms(land(ground), weather),
        }
    }
}

/// `x` as a colour channel's number.
fn f32_of(x: f64) -> f32 {
    kn_shell::draw::f32_of(x)
}

/// The ground's own colour: the sea, or the land by its height.
fn land(ground: &Ground) -> [f32; 3] {
    if ground.coast.value() <= 0.0 {
        return SEA;
    }
    mix(LOW_LAND, HIGH_LAND, f32_of(ground.height.value() / 1_400.0))
}

/// `hpa` from 980 (blue) through 1013 (white) to 1040 (red), darkened along each 4 hPa isobar.
fn pressure(hpa: f64) -> [f32; 3] {
    let t = f32_of(((hpa - 980.0) / 60.0).clamp(0.0, 1.0));
    let c = if t < 0.55 {
        mix([0.15, 0.3, 0.85], [0.92, 0.92, 0.95], t / 0.55)
    } else {
        mix([0.92, 0.92, 0.95], [0.85, 0.2, 0.15], (t - 0.55) / 0.45)
    };
    // The line fades out at its sides, so that a cell it creeps over darkens little by little and not all at once.
    let band = (hpa / 4.0).rem_euclid(1.0);
    let off = kn_math::det::min(band, 1.0 - band);
    let line = f32_of(((LINE + EDGE - off) / (2.0 * EDGE)).clamp(0.0, 1.0));
    scale(c, 1.0 - 0.55 * line)
}

/// `celsius` from −20 (deep blue) through 0 (pale cyan) and 15 (green-yellow) to 35 (red).
pub(crate) fn temperature(celsius: f64) -> [f32; 3] {
    let stops =
        [(-20.0, [0.1, 0.15, 0.6]), (0.0, [0.7, 0.9, 0.95]), (15.0, [0.75, 0.85, 0.3]), (35.0, [0.85, 0.15, 0.1])];
    ramp(&stops, celsius)
}

/// `base` under the road film's water (to 1 kg/m²) blue, its ice cyan, and the snow (to 10 kg/m²) white.
pub(crate) fn wet(base: [f32; 3], cover: &Cover) -> [f32; 3] {
    let water = mix(base, [0.1, 0.35, 0.95], f32_of((cover.film.water.value() / 1.0).clamp(0.0, 1.0)));
    let iced = mix(water, [0.4, 0.95, 0.95], f32_of((cover.film.ice.value() / 0.5).clamp(0.0, 1.0)));
    mix(iced, [0.97, 0.97, 1.0], f32_of((cover.snow.water.value() / 10.0).clamp(0.0, 1.0)))
}

/// `base` under the rain, 0 to 30 mm/h green through yellow to red, and magenta where a storm stands.
fn storms(base: [f32; 3], weather: &Sample) -> [f32; 3] {
    let rate = weather.rate.value() * 3_600.0;
    if rate <= 0.0 {
        return scale(base, 0.6);
    }
    if weather.energy.value() > 400.0 {
        return [0.85, 0.2, 0.85];
    }
    let stops =
        [(0.0, [0.2, 0.6, 0.25]), (2.0, [0.35, 0.85, 0.3]), (10.0, [0.95, 0.85, 0.2]), (30.0, [0.9, 0.2, 0.15])];
    ramp(&stops, rate)
}

/// `x` along `stops`, each a value and its colour, the values rising; held at either end.
fn ramp(stops: &[(f64, [f32; 3])], x: f64) -> [f32; 3] {
    let mut out = stops.first().map_or([0.0; 3], |s| s.1);
    for pair in stops.windows(2) {
        if let [(a, ca), (b, cb)] = pair
            && x > *a
        {
            out = mix(*ca, *cb, f32_of(((x - a) / (b - a)).clamp(0.0, 1.0)));
        }
    }
    out
}

/// `a` to `b` by `t`.
pub(crate) fn mix(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    let [a0, a1, a2] = a;
    let [b0, b1, b2] = b;
    let t = t.clamp(0.0, 1.0);
    [a0 + (b0 - a0) * t, a1 + (b1 - a1) * t, a2 + (b2 - a2) * t]
}

/// `c` times `k`.
fn scale(c: [f32; 3], k: f32) -> [f32; 3] {
    let [r, g, b] = c;
    [r * k, g * k, b * k]
}
