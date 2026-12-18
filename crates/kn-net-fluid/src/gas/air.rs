//! A gas's constants, the atmosphere every gauge pressure is measured from, and ISO 8778's reference air.

use kn_units::{JoulesPerKilogramKelvin, Kelvin, KilogramsPerCubicMeter, PascalSeconds, Pascals};

/// An ideal gas: `p = ρ R T`, its heat capacities' ratio constant.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Gas {
    /// Its specific gas constant `R`.
    pub constant: JoulesPerKilogramKelvin,
    /// The ratio of its heat capacities, `γ = c_p / c_v`.
    pub gamma: f64,
    /// Its dynamic viscosity at working temperature.
    pub viscosity: PascalSeconds,
}

impl Gas {
    /// Its specific heat at constant pressure, `c_p = γ R / (γ − 1)`.
    #[must_use]
    pub fn specific_heat(&self) -> JoulesPerKilogramKelvin {
        JoulesPerKilogramKelvin::new(self.gamma * self.constant.value() / (self.gamma - 1.0))
    }
}

/// Dry air: `R = R* / M = 8.314 32 / 0.028 964 4 = 287.05 J/(kg·K)` (ISO 2533:1975, the standard atmosphere),
/// `γ = 1.4` (Moran and Shapiro, *Fundamentals of Engineering Thermodynamics*, table A-20, at 300 K), and
/// `μ = 1.81e-5 Pa·s` at 20 °C (White, *Fluid Mechanics*, table A.2; `validation.md` PNE-03's Reynolds number).
pub const AIR: Gas =
    Gas { constant: JoulesPerKilogramKelvin::new(287.05), gamma: 1.4, viscosity: PascalSeconds::new(1.81e-5) };

/// The atmosphere every gauge pressure is measured from: ISO 2533's 101 325 Pa at sea level.
pub const ATMOSPHERE: Pascals = Pascals::new(101_325.0);

/// The reference air a valve's sonic conductance is stated in: 293.15 K, 100 kPa, 65 % relative humidity
/// (ISO 8778:2003).
pub const REFERENCE_TEMPERATURE: Kelvin = Kelvin::STANDARD_AMBIENT;

/// The reference air's density, 1.185 kg/m³ (ISO 8778:2003; ISO 6358-1:2013 §3).
pub const REFERENCE_DENSITY: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1.185);
