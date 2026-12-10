//! Fluid elements: gauge pressure (Pa, the reference is the atmosphere) and volume flow (m³/s) on `Network<f64>`.
//! Hydraulic oil, fuel and coolant are the same elements with different [`Fluid`]s.

mod burner;
mod compress;
mod cylinder;
mod hose;
mod orifice;
mod pump;
mod tank;
mod valve;
mod valves;
mod volume;

pub use burner::Burner;
pub use cylinder::Cylinder;
pub use hose::Hose;
pub use orifice::Orifice;
pub use pump::Pump;
pub use tank::Tank;
pub use valve::DirectionalValve;
pub use valves::{Check, Relief, Thermostat};
pub use volume::Volume;

use kn_units::{JoulesPerKilogram, JoulesPerKilogramKelvin, KilogramsPerCubicMeter, PascalSeconds, Pascals};

/// A liquid's properties.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fluid {
    /// Density.
    pub density: KilogramsPerCubicMeter,
    /// Dynamic viscosity at working temperature.
    pub viscosity: PascalSeconds,
    /// Effective bulk modulus, the hoses' compliance and entrained air included.
    pub bulk_modulus: Pascals,
    /// Specific heat capacity.
    pub specific_heat: JoulesPerKilogramKelvin,
    /// Lower heating value, for a fuel (zero otherwise).
    pub heating_value: JoulesPerKilogram,
}

/// ISO VG 46 mineral hydraulic oil at 50 °C: 870 kg/m³, 30 mm²/s; an effective bulk modulus of 1.0 GPa with hoses
/// (Merritt, *Hydraulic Control Systems*, section 2.3: 1.4 GPa for the oil alone, less in a real circuit).
pub const HYDRAULIC_OIL: Fluid = Fluid {
    density: KilogramsPerCubicMeter::new(870.0),
    viscosity: PascalSeconds::new(0.026),
    bulk_modulus: Pascals::new(1.0e9),
    specific_heat: JoulesPerKilogramKelvin::new(1880.0),
    heating_value: JoulesPerKilogram::new(0.0),
};

/// Diesel fuel (EN 590) at 20 °C: 835 kg/m³, 3.5 mm²/s, a lower heating value of 42.6 MJ/kg.
pub const DIESEL: Fluid = Fluid {
    density: KilogramsPerCubicMeter::new(835.0),
    viscosity: PascalSeconds::new(0.0029),
    bulk_modulus: Pascals::new(1.4e9),
    specific_heat: JoulesPerKilogramKelvin::new(2050.0),
    heating_value: JoulesPerKilogram::new(42.6e6),
};

/// A 50 % ethylene glycol coolant at 80 °C: 1,040 kg/m³, 1.0 mPa·s, 3,550 J/(kg·K) (ASHRAE *Handbook:
/// Fundamentals*, ch. 31).
pub const COOLANT: Fluid = Fluid {
    density: KilogramsPerCubicMeter::new(1040.0),
    viscosity: PascalSeconds::new(0.001),
    bulk_modulus: Pascals::new(2.0e9),
    specific_heat: JoulesPerKilogramKelvin::new(3550.0),
    heating_value: JoulesPerKilogram::new(0.0),
};
