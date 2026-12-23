//! The sunlight a solar panel gets from the weather (`weather-radiation.md` §2.4): the sky's beam, its diffuse light and the
//! ground's reflection on the panel's own slope ([`kn_weather_radiation::Plane`]), less what lies on its glass; and how
//! warm its cells run. The panel itself is `kn_net::dc::Panel`, on whatever network it feeds.
//!
//! Snow over 10 mm deep takes the light by `exp(−0.08 d)` in millimetres (the design's own figure). It slides off a panel
//! steeper than 35° once the air is over freezing, and otherwise melts and settles as the ground's does.

use kn_math::det;
use kn_net::dc::{Panel, PanelSpec};
use kn_units::{Kelvin, KilogramsPerSquareMeterSecond, Radians, Seconds, WattsPerSquareMeter};
use kn_weather::Light;
use kn_weather_radiation::Plane;
use kn_weather_radiation::air::extraterrestrial;
use kn_weather_surface::Snowpack;
use kn_weather_synoptic::{PrecipKind, Sample};

/// The snow that starts to take the light, mm, and what each millimetre of it takes.
const THIN: f64 = 10.0;
const DIMS: f64 = 0.08;
/// The slope snow slides off once it thaws, rad: 35°.
const SLIDES: f64 = 35.0 * core::f64::consts::PI / 180.0;
/// Water's freezing point, K.
const FREEZING: f64 = 273.15;
/// Snow's and a clear ground's share of the light given back: fresh snow 0.80, grass 0.22.
const WHITE: f64 = 0.80;
const GREEN: f64 = 0.22;
/// What melts snow on a panel for each kelvin of warm air, W/(m²·K), and of the light it lies in, the share it takes.
const WARMS: f64 = 12.0;
const TAKES: f64 = 0.2;

/// Panels on a roof or a frame.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tilted {
    /// Their slope from level.
    pub tilt: Radians,
    /// The way they face, clockwise from north.
    pub faces: Radians,
    /// The share of the light dirt takes, 0 clean.
    pub dirt: f64,
    /// The snow on them.
    pub snow: Snowpack,
}

impl Tilted {
    /// Clean panels sloped `tilt` and facing `faces`.
    #[must_use]
    pub fn new(tilt: Radians, faces: Radians) -> Self {
        Self { tilt, faces, dirt: 0.0, snow: Snowpack::default() }
    }

    /// The light on their glass under `light`, over ground that is `snowy` or not.
    #[must_use]
    pub fn falls(&self, light: &Light, snowy: bool) -> WattsPerSquareMeter {
        self.falls_past(light, snowy, 1.0)
    }

    /// The same where the beam reaches only `lit` of them, past a tree, a wall or a chimney ([`kn_terrain_world::Caster`]): all are taken to
    /// have the same mean light. Cells in series would lose more than their share.
    #[must_use]
    pub fn falls_past(&self, light: &Light, snowy: bool, lit: f64) -> WattsPerSquareMeter {
        let [x, y, z] = light.sun.direction();
        let (sin_t, cos_t) = det::sin_cos(self.tilt.value());
        let (sin_f, cos_f) = det::sin_cos(self.faces.value());
        let incidence = x * sin_t * sin_f + y * cos_t - z * sin_t * cos_f;
        let up = light.sun.cos_zenith();
        let plane = Plane {
            tilt: self.tilt,
            incidence: if up > 0.0 { incidence } else { 0.0 },
            albedo: if snowy { WHITE } else { GREEN },
            lit,
        };
        plane.hdkr(light.sunlight, up, extraterrestrial(light.sun.day_of_year()))
    }

    /// The share of that light that gets past the snow and the dirt.
    #[must_use]
    pub fn passes(&self) -> f64 {
        let deep = self.snow.depth().value() * 1e3;
        let snow = if deep > THIN { det::exp(-DIMS * deep) } else { 1.0 };
        snow * (1.0 - self.dirt.clamp(0.0, 1.0))
    }

    /// `dt` of `weather` over them, in `falls` of light on their glass: the snow falls, settles, slides and melts.
    pub fn stand(&mut self, weather: &Sample, falls: WattsPerSquareMeter, dt: Seconds) {
        let air = weather.temperature;
        if matches!(weather.kind, PrecipKind::DrySnow | PrecipKind::WetSnow) {
            let rate = weather.rate.value().max(0.0) * det::cos(self.tilt.value()).max(0.0);
            self.snow.fall(KilogramsPerSquareMeterSecond::new(rate), air, dt);
        }
        if self.snow.water.value() <= 0.0 {
            return;
        }
        let over = air.value() - FREEZING;
        if over > 0.0 && self.tilt.value() > SLIDES {
            self.snow = Snowpack::default();
            return;
        }
        self.snow.settle(dt);
        let _ = self.snow.melt(WattsPerSquareMeter::new(WARMS * over + TAKES * falls.value()), dt);
    }

    /// Shines `falls` of light in air at `air` on `panel`, past the snow and the dirt.
    pub fn shine(&self, panel: &mut Panel, spec: &PanelSpec, falls: WattsPerSquareMeter, air: Kelvin) {
        let light = WattsPerSquareMeter::new(falls.value() * self.passes());
        panel.shine(light, Panel::cells_at(spec, light, air));
    }
}

#[cfg(test)]
mod tests;
