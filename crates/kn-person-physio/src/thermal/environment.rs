//! What surrounds the body, and what it wears.

use kn_math::det;
use kn_units::{Kelvin, Kilograms, Meters, MetersPerSecond, SquareMeters};

/// What the body is in.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Medium {
    /// Air: convection by the wind and the body's own motion, radiation, sweat evaporating.
    Air,
    /// Water: convection about 40 times air's (`person-physiology-camera.md` §4.2), no evaporation.
    Water,
}

/// The surroundings of the body: outdoors from the weather (`ComfortEnvironment`, `weather.md`), in a cab from its
/// `kn-net-heat` air node.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Surroundings {
    /// Air or water.
    pub medium: Medium,
    /// The air's (or water's) temperature.
    pub temperature: Kelvin,
    /// The mean radiant temperature of what the body sees (the sky, walls, a heater, the sun's share).
    pub radiant: Kelvin,
    /// The air's speed past the body, the wind at the body's height. Unused in water.
    pub air_speed: MetersPerSecond,
    /// Relative humidity, 0 to 1. Unused in water.
    pub humidity: f64,
}

impl Surroundings {
    /// Still air at `temperature`, its radiant temperature the same, at 50 % humidity: an indoor room or a shut cab.
    #[must_use]
    pub fn still_air(temperature: Kelvin) -> Self {
        Self {
            medium: Medium::Air,
            temperature,
            radiant: temperature,
            air_speed: MetersPerSecond::new(0.1),
            humidity: 0.5,
        }
    }
}

/// Clothing's soaking cut of its insulation (§1.2).
const SOAKED_CUT: f64 = 0.45;

/// The clothing worn.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Clothing {
    /// The dry insulation, clo (1 clo = 0.155 m²·K/W): 0.8 for workwear, 1.6 for winter gear (§1.2).
    pub insulation: f64,
    /// How soaked it is, 0 dry to 1 wet through, from rain or wading; it dries indoors.
    pub wetness: f64,
}

impl Clothing {
    /// Standard workwear, 0.8 clo, dry.
    pub const WORKWEAR: Self = Self { insulation: 0.8, wetness: 0.0 };
    /// Winter gear, 1.6 clo, dry.
    pub const WINTER: Self = Self { insulation: 1.6, wetness: 0.0 };

    /// The insulation as worn, clo: cut by up to 45 % in proportion to the soaking.
    #[must_use]
    pub fn effective(self) -> f64 {
        self.insulation.max(0.0) * (1.0 - SOAKED_CUT * det::clamp(self.wetness, 0.0, 1.0))
    }
}

/// The DuBois body surface area `A_D = 0.202 W^0.425 H^0.725` (DuBois & DuBois, "A formula to estimate the
/// approximate surface area if height and weight be known", *Arch. Intern. Med.* 17, 1916): 1.956 m² for 80 kg and
/// 1.755 m.
#[must_use]
pub fn body_area(mass: Kilograms, stature: Meters) -> SquareMeters {
    SquareMeters::new(0.202 * det::pow(mass.value().max(1.0), 0.425) * det::pow(stature.value().max(0.1), 0.725))
}

/// ISO 7243's wet-bulb globe temperature: outdoors in sun `0.7 T_nw + 0.2 T_g + 0.1 T_a`, indoors or shaded
/// `0.7 T_nw + 0.3 T_g` (ISO 7243:2017, eqs. 1 and 2), from the natural wet bulb `natural_wet`, the globe `globe` and
/// the air `air`.
#[must_use]
pub fn wbgt(natural_wet: Kelvin, globe: Kelvin, air: Kelvin, in_sun: bool) -> Kelvin {
    let c = if in_sun {
        0.7 * natural_wet.to_celsius() + 0.2 * globe.to_celsius() + 0.1 * air.to_celsius()
    } else {
        0.7 * natural_wet.to_celsius() + 0.3 * globe.to_celsius()
    };
    Kelvin::from_celsius(c).unwrap_or(Kelvin::ABSOLUTE_ZERO)
}
