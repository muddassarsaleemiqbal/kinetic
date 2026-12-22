//! The sun and the sky on a machine's own heat network (`weather-radiation.md` §3.3): each outside panel of it as the way it faces now, so the
//! side turned to the sun runs hot and a cab behind glass hotter still, and under a clear night its roof falls below the air.
//!
//! A panel takes in the sunlight on its plane by the Hay–Davies–Klucher–Reindl sky ([`Plane::hdkr`]) and the longwave of what it sees, sky above and ground
//! below; the wind over it is the wind past the machine (`h = 2.8 + 3 V`, [`convection`]). Behind glass, what the pane lets through warms what it falls on.
//! Indoors there is no sun, and everything round it glows at the air's temperature.

use kn_math::{DQuat, DVec3};
use kn_net::heat::{HeatSource, Outside, Sky};
use kn_net::{Domain, Handle, Network, Node};
use kn_units::{Kelvin, MetersPerSecond, Pascals, Radians, SquareMeters, Watts, WattsPerKelvin, WattsPerSquareMeter};
use kn_weather::world::Light;
use kn_weather_radiation::air::extraterrestrial;
use kn_weather_radiation::ground::convection;
use kn_weather_radiation::sky::black_body;
use kn_weather_radiation::{Irradiance, Plane};

/// What a machine stands in.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Day {
    /// Toward the sun, world axes, and the cosine of its zenith.
    pub sun: (DVec3, f64),
    /// The sunlight under the clouds, and what comes in above the air.
    pub sunlight: (Irradiance, WattsPerSquareMeter),
    /// The sky's longwave.
    pub longwave: WattsPerSquareMeter,
    /// The air's temperature and its wind, m/s.
    pub air: (Kelvin, DVec3),
    /// The water vapour in that air.
    pub vapour: Pascals,
    /// The ground's temperature and the share of sunlight it throws back.
    pub ground: (Kelvin, f64),
}

impl Day {
    /// The day `light` makes, in air `air` with `vapour` in it, over ground `ground`.
    #[must_use]
    pub fn of(light: &Light, air: (Kelvin, DVec3), vapour: Pascals, ground: (Kelvin, f64)) -> Self {
        Self {
            sun: (DVec3::from_array(light.sun.direction()), light.sun.cos_zenith()),
            sunlight: (light.sunlight, extraterrestrial(light.sun.day_of_year())),
            longwave: light.longwave,
            air,
            vapour,
            ground,
        }
    }
}

/// One outside panel: which way it faces, how much of it there is, and what light does at it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Panel {
    /// Its outward normal, body axes.
    pub faces: DVec3,
    /// Its area.
    pub area: SquareMeters,
    /// The share of sunlight it takes in: 0.85 black paint, 0.25 white, 0.1 glass.
    pub takes: f64,
    /// Its longwave emissivity, 0.9 for paint and 0.84 for glass.
    pub emits: f64,
    /// The share of sunlight it lets through, nothing but for glass.
    pub passes: f64,
}

/// A machine's outside, each panel on its node of the machine's heat network.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Soaked {
    panels: Vec<(Panel, Handle<Outside>)>,
    /// What the sunlight through its glass falls on.
    inside: Option<Handle<HeatSource>>,
    /// Whether it stands under a roof.
    pub indoors: bool,
}

impl Soaked {
    /// An outside with no panel yet; sunlight through its glass warms `inside`.
    #[must_use]
    pub fn new(net: &mut Network<f64>, inside: Option<Node>) -> Self {
        let inside = inside.map(|node| net.add(HeatSource::new(node)));
        Self { panels: Vec::new(), inside, indoors: false }
    }

    /// Puts `panel` on it, its steel or glass at `node`, in still air at `air` until the first day.
    pub fn panel(&mut self, net: &mut Network<f64>, node: Node, panel: Panel, air: Kelvin) {
        debug_assert!(net.domain(node) == Some(Domain::Thermal), "a panel's node holds heat");
        let ua = WattsPerKelvin::new(convection(MetersPerSecond::new(0.0)).value() * panel.area.value());
        let sky = Sky { air, ua, sunlight: Watts::new(0.0), longwave: black_body(air) };
        self.panels.push((panel, net.add(Outside::new(node, panel.area, panel.emits, sky))));
    }

    /// Sets what stands round each panel in `day`, the machine turned as `rotation` and moving at `v`, m/s. Once a second is often enough.
    pub fn stand(&self, net: &mut Network<f64>, (rotation, v): (DQuat, DVec3), day: &Day) {
        let (air, wind) = day.air;
        let h = convection(MetersPerSecond::new((wind - v).length())).value();
        let (sunlight, above) = day.sunlight;
        let mut through = 0.0;
        for (panel, handle) in &self.panels {
            let normal = rotation * panel.faces;
            let plane = Plane {
                tilt: Radians::new(kn_math::det::acos(normal.y.clamp(-1.0, 1.0))),
                incidence: normal.dot(day.sun.0),
                albedo: day.ground.1,
                lit: 1.0,
            };
            let lit =
                if self.indoors { 0.0 } else { plane.hdkr(sunlight, day.sun.1, above).value() * panel.area.value() };
            let sees = plane.sky_view();
            let longwave = if self.indoors {
                black_body(air).value()
            } else {
                sees * day.longwave.value() + (1.0 - sees) * black_body(day.ground.0).value()
            };
            through += lit * panel.passes;
            if let Some(outside) = net.get_mut(*handle) {
                outside.set(Sky {
                    air,
                    ua: WattsPerKelvin::new(h * panel.area.value()),
                    sunlight: Watts::new(lit * panel.takes),
                    longwave: WattsPerSquareMeter::new(longwave),
                });
            }
        }
        if let Some(source) = self.inside.and_then(|h| net.get_mut(h)) {
            source.power = Watts::new(through);
        }
    }
}

#[cfg(test)]
mod tests;
