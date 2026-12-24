//! A machine's oil tank out in the weather: its circuit's oil ([`HydraulicOil`]) behind painted steel that the sun, the sky and the wind work on
//! ([`Soaked`]).

use kn_couple_machines::{HydraulicOil, HydraulicOilSpec};
use kn_couple_weather::{Day, Panel, Soaked};
use kn_math::{DQuat, DVec3};
use kn_net::Network;
use kn_units::{Kelvin, Seconds, SquareMeters, WattsPerSquareMeter};
use kn_weather_radiation::Irradiance;
use kn_weather_radiation::moist::vapour;

/// Where it stands.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Site {
    /// A workshop at 20 °C.
    #[default]
    Shop,
    /// Out in a still, overcast frost of −15 °C.
    Frost,
    /// Out on a summer's afternoon of 38 °C, the sun 65° up.
    Summer,
}

impl Site {
    /// Its name on a panel.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Shop => "in a workshop at 20 °C",
            Self::Frost => "out in a frost of -15 °C",
            Self::Summer => "in the sun at 38 °C",
        }
    }

    /// The next colder one, or itself.
    #[must_use]
    pub const fn colder(self) -> Self {
        match self {
            Self::Summer => Self::Shop,
            Self::Shop | Self::Frost => Self::Frost,
        }
    }

    /// The next warmer one, or itself.
    #[must_use]
    pub const fn warmer(self) -> Self {
        match self {
            Self::Frost => Self::Shop,
            Self::Shop | Self::Summer => Self::Summer,
        }
    }

    /// Its weather: air, °C, and wind, m/s; the beam and the scattered sunlight and the sky's longwave, W/m².
    #[must_use]
    pub fn day(self) -> Day {
        let (air, wind, beam, scattered, longwave) = match self {
            // Walls and a roof at the air's temperature.
            Self::Shop => (20.0, 0.1, 0.0, 0.0, 419.0),
            Self::Frost => (-15.0, 0.5, 0.0, 0.0, 240.0),
            Self::Summer => (38.0, 1.0, 850.0, 110.0, 420.0),
        };
        let up = 65.0_f64.to_radians();
        let sun = DVec3::new(libm::cos(up), libm::sin(up), 0.0);
        let air = Kelvin::from_celsius(air).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let flux = WattsPerSquareMeter::new;
        let light = Irradiance { direct: flux(beam), diffuse: flux(scattered), global: flux(beam * sun.y + scattered) };
        Day {
            sun: (sun, sun.y),
            sunlight: (light, flux(1_361.0)),
            longwave: flux(longwave),
            air: (air, DVec3::X * wind),
            vapour: vapour(air, 0.5),
            ground: (air, 0.2),
        }
    }
}

/// A tank and what is in it.
pub struct OilTank {
    /// Its oil.
    pub oil: HydraulicOil,
    skin: Soaked,
    day: Day,
}

/// Dark paint: what it takes of sunlight, and its longwave emissivity.
const PAINT: (f64, f64) = (0.80, 0.90);

impl OilTank {
    /// A tank of `size`, m along x, up and along z, of `spec`'s oil at `start`, standing in `day`.
    #[must_use]
    pub fn new(spec: &HydraulicOilSpec, size: DVec3, start: Kelvin, day: Day) -> Self {
        let mut oil = HydraulicOil::new(spec, start);
        let node = oil.node();
        let mut skin = Soaked::new(&mut oil.heat, None);
        for (faces, area) in [(DVec3::X, size.y * size.z), (DVec3::Y, size.x * size.z), (DVec3::Z, size.x * size.y)] {
            for faces in [faces, -faces] {
                let area = SquareMeters::new(area);
                let panel = Panel { faces, area, takes: PAINT.0, emits: PAINT.1, passes: 0.0 };
                skin.panel(&mut oil.heat, node, panel, day.air.0);
            }
        }
        let mut tank = Self { oil, skin, day };
        tank.stand(DQuat::IDENTITY, DVec3::ZERO, day);
        tank
    }

    /// Sets the weather round it, its machine turned as `rotation` and moving at `v`, m/s.
    pub fn stand(&mut self, rotation: DQuat, v: DVec3, day: Day) {
        self.day = day;
        self.skin.stand(&mut self.oil.heat, (rotation, v), &day);
    }

    /// Leaves it standing for `hours` with its machine off, and gives `circuit` the oil as it is then. Says whether its heat's solves settled.
    pub fn soak(&mut self, circuit: &mut Network<f64>, hours: u32) -> bool {
        self.oil.rest();
        let settled = (0..6 * hours).all(|_| self.oil.heat.step(Seconds::new(600.0)).is_ok_and(|r| r.converged));
        self.oil.fill(circuit);
        settled
    }

    /// After `circuit`'s commit of `dt`. Says whether its heat's solve settled.
    pub fn step(&mut self, circuit: &mut Network<f64>, dt: Seconds) -> bool {
        self.oil.step(circuit, self.day.air.0, dt)
    }

    /// Its oil's temperature, °C, and viscosity, mm²/s.
    #[must_use]
    pub fn reads(&self) -> (f64, f64) {
        let at = self.oil.temperature();
        (at.to_celsius(), 1e6 * self.oil.oil.viscosity(at).value())
    }
}
