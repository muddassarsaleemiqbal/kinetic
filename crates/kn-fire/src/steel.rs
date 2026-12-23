//! Structural steel in a fire (`damage-wear-impacts.md` §7.2), to EN 1993-1-2:2005.
//!
//! - Its softening: the reduction factors `k_y,θ` (effective yield strength) and `k_E,θ` (slope of the linear elastic
//!   range) of Table 3.1, linear between the table's rows as §3.2.1 allows.
//! - Its heating unprotected (§4.2.5.1): each step
//!
//! ```text
//! Δθ_a = k_sh (A_m/V) / (c_a ρ_a) · ḣ_net · Δt
//! ḣ_net = α_c (θ_g − θ_a) + Φ ε_m ε_f σ [(θ_g + 273)⁴ − (θ_a + 273)⁴]      (EN 1991-1-2 §3.1)
//! ```
//!
//!   with α_c 25 W/(m²·K), ε_m 0.7, ε_f 1.0 and Φ 1, ρ_a 7850 kg/m³ and the specific heat `c_a(θ)` of §3.4.1.2. The
//!   gas around it is the standard ISO 834 fire, `θ_g = 20 + 345 log₁₀(8t + 1)` (EN 1991-1-2 §3.2.1, t in minutes),
//!   or a temperature the world gives.

use kn_math::det;
use kn_units::{Kelvin, Seconds};

use crate::aluminium;

/// EN 1993-1-2 Table 3.1: steel temperature (°C), `k_y,θ`, `k_E,θ`.
const TABLE: [(f64, f64, f64); 12] = [
    (20.0, 1.0, 1.0),
    (100.0, 1.0, 1.0),
    (200.0, 1.0, 0.9),
    (300.0, 1.0, 0.8),
    (400.0, 1.0, 0.7),
    (500.0, 0.78, 0.6),
    (600.0, 0.47, 0.31),
    (700.0, 0.23, 0.13),
    (800.0, 0.11, 0.09),
    (900.0, 0.06, 0.0675),
    (1000.0, 0.04, 0.045),
    (1100.0, 0.02, 0.0225),
];

/// The table's last row, 1200 °C, where both factors reach zero.
const LAST: (f64, f64, f64) = (1200.0, 0.0, 0.0);

/// The table read at `celsius`, column `pick`, linear between rows; 1 below 20 °C and 0 above 1200 °C.
fn read(celsius: f64, pick: fn(&(f64, f64, f64)) -> f64) -> f64 {
    let mut below = (f64::NEG_INFINITY, 1.0, 1.0);
    for row in TABLE.iter().chain(core::iter::once(&LAST)) {
        if celsius <= row.0 {
            let span = row.0 - below.0;
            if !span.is_finite() || span <= 0.0 {
                return pick(row);
            }
            let s = (celsius - below.0) / span;
            return pick(&below) + s * (pick(row) - pick(&below));
        }
        below = *row;
    }
    0.0
}

/// `k_y,θ`, the share of its 20 °C yield strength steel keeps at `temperature`.
#[must_use]
pub fn yield_reduction(temperature: Kelvin) -> f64 {
    read(temperature.to_celsius(), |r| r.1)
}

/// `k_E,θ`, the share of its 20 °C elastic modulus steel keeps at `temperature`.
#[must_use]
pub fn modulus_reduction(temperature: Kelvin) -> f64 {
    read(temperature.to_celsius(), |r| r.2)
}

/// Steel's specific heat at `celsius`, J/(kg·K) (EN 1993-1-2 §3.4.1.2), with its peak at the 735 °C phase change.
#[must_use]
pub fn specific_heat(celsius: f64) -> f64 {
    let t = celsius.clamp(20.0, 1200.0);
    if t < 600.0 {
        425.0 + 0.773 * t - 1.69e-3 * t * t + 2.22e-6 * t * t * t
    } else if t < 735.0 {
        666.0 + 13002.0 / (738.0 - t)
    } else if t < 900.0 {
        545.0 + 17820.0 / (t - 731.0)
    } else {
        650.0
    }
}

/// Steel's density, kg/m³ (EN 1993-1-2 §3.2.2).
pub const DENSITY: f64 = 7850.0;
/// The convective coefficient for a standard fire, W/(m²·K) (EN 1991-1-2 §3.2.1).
pub const CONVECTION: f64 = 25.0;
/// Steel's surface emissivity (EN 1993-1-2 §2.2), times the fire's 1.0.
pub const EMISSIVITY: f64 = 0.7;
/// Stefan–Boltzmann's constant, W/(m²·K⁴).
pub const STEFAN_BOLTZMANN: f64 = 5.67e-8;

/// The gas around a member.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Exposure {
    /// The standard ISO 834 fire, from its ignition.
    Standard,
    /// A gas at this temperature.
    Gas(Kelvin),
}

impl Exposure {
    /// The gas temperature at `time` since ignition, °C.
    #[must_use]
    pub fn celsius(self, time: Seconds) -> f64 {
        match self {
            Self::Standard => 20.0 + 345.0 * det::log10(8.0 * time.value().max(0.0) / 60.0 + 1.0),
            Self::Gas(t) => t.to_celsius(),
        }
    }
}

/// What a member is made of.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Made {
    /// Structural steel.
    #[default]
    Steel,
    /// Aluminium 6082-T6 ([`crate::aluminium`]).
    Aluminium,
}

/// An unprotected member heating in a fire.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Member {
    /// Its section factor `A_m/V`, the heated surface over the volume, 1/m.
    pub section_factor: f64,
    /// Its shadow factor `k_sh` (1 for a box or a tube; EN 1993-1-2 §4.2.5.1(4) for an open section).
    pub shadow: f64,
    /// Its temperature.
    pub temperature: Kelvin,
    /// What it is made of.
    #[serde(default)]
    pub made: Made,
    /// The hottest it has been.
    #[serde(default = "cold")]
    pub hottest: Kelvin,
}

/// The hottest a member has been that says nothing of it.
const fn cold() -> Kelvin {
    Kelvin::STANDARD_AMBIENT
}

impl Member {
    /// One of `made` at the air's usual temperature, its section factor `section_factor`, 1/m, and no shadow.
    #[must_use]
    pub const fn new(made: Made, section_factor: f64) -> Self {
        let air = Kelvin::STANDARD_AMBIENT;
        Self { section_factor, shadow: 1.0, temperature: air, made, hottest: air }
    }

    /// The shares of its cold yield strength and of its cold modulus it has now.
    #[must_use]
    pub fn keeps(&self) -> [f64; 2] {
        match self.made {
            Made::Steel => [yield_reduction(self.temperature), modulus_reduction(self.temperature)],
            Made::Aluminium => aluminium::keeps(self.temperature, self.hottest),
        }
    }

    /// The net heat flux into its surface from gas at `gas` °C, W/m².
    #[must_use]
    pub fn flux(&self, gas: f64) -> f64 {
        let steel = self.temperature.to_celsius();
        let radiation = det::pow(gas + 273.0, 4.0) - det::pow(steel + 273.0, 4.0);
        let black = match self.made {
            Made::Steel => EMISSIVITY,
            Made::Aluminium => aluminium::EMISSIVITY,
        };
        CONVECTION * (gas - steel) + black * STEFAN_BOLTZMANN * radiation
    }

    /// Heats it for `dt` in `exposure`, from `time` since ignition. The step should stay within §4.2.5.1(6)'s 5 s.
    pub fn heat(&mut self, exposure: Exposure, time: Seconds, dt: Seconds) {
        let steel = self.temperature.to_celsius();
        let holds = match self.made {
            Made::Steel => specific_heat(steel) * DENSITY,
            Made::Aluminium => aluminium::HEAT * aluminium::DENSITY,
        };
        let rise = self.shadow * self.section_factor / holds * self.flux(exposure.celsius(time)) * dt.value();
        if let Some(t) = Kelvin::from_celsius(steel + rise) {
            self.temperature = t;
            self.hottest = Kelvin::new(det::max(t.value(), self.hottest.value())).unwrap_or(t);
        }
    }

    /// Its effective yield strength now, from its 20 °C value `f_y` (Pa).
    #[must_use]
    pub fn yield_strength(&self, f_y: f64) -> f64 {
        self.keeps()[0] * f_y
    }
}

#[cfg(test)]
mod tests;
