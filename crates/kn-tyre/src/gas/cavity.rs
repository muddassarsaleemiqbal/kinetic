//! The cavity and its air (`tyres.md` §3.1), the ideal gas law:
//!
//! ```text
//! V_torus = 0.70 (π / 4) ((2 r₀)² − D_r²) W
//! V_gas   = V_torus (1 − f_ballast) − ΔV(δ),     ΔV ≈ 0.35 a b_eff δ
//! p_abs   = m R T / V_gas,                       R = 287.05 J/(kg·K)
//! ```
//!
//! Liquid ballast (75 % water with antifreeze or CaCl₂ at 1,100–1,280 kg/m³ in a tractor tyre) fills part of the torus:
//! it is the wheel's mass, and it leaves the air less room, so the same air stands at a higher pressure.

use kn_units::{CubicMeters, Kelvin, Kilograms, KilogramsPerCubicMeter, Meters, Pascals};

/// The specific gas constant of dry air, J/(kg·K).
pub const R_AIR: f64 = 287.05;

/// The standard atmosphere's pressure (ISO 2533:1975).
pub const ATMOSPHERE: Pascals = Pascals::new(101_325.0);

/// The share of the torus between rim and tread the air may fill.
const FILL: f64 = 0.70;

/// The share of the patch's area times its deflection the cavity loses.
const DEFLECTION_SHARE: f64 = 0.35;

/// The least volume the air is given, so a crushed cavity reads a finite pressure.
const LEAST: f64 = 1e-6;

/// A tyre's cavity.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cavity {
    /// The torus's volume `V_torus`.
    pub torus: CubicMeters,
    /// The share of it filled with liquid ballast, `f_ballast`.
    pub ballast: f64,
}

impl Cavity {
    /// The cavity of a tyre of free radius `free`, rim diameter `rim` and section width `width`, with a share
    /// `ballast` of liquid.
    #[must_use]
    pub fn of(free: Meters, rim: Meters, width: Meters, ballast: f64) -> Self {
        let (d, dr) = (2.0 * free.value(), rim.value());
        let v = FILL * core::f64::consts::FRAC_PI_4 * (d * d - dr * dr).max(0.0) * width.value().max(0.0);
        Self { torus: CubicMeters::new(v), ballast: ballast.clamp(0.0, 1.0) }
    }

    /// The air's volume at deflection `deflection` with a patch `half_length` long and `tread` wide.
    #[must_use]
    pub fn gas_volume(&self, half_length: Meters, tread: Meters, deflection: Meters) -> CubicMeters {
        let dv = DEFLECTION_SHARE * half_length.value() * tread.value() * deflection.value().max(0.0);
        CubicMeters::new((self.torus.value() * (1.0 - self.ballast) - dv).max(LEAST))
    }

    /// The ballast's mass at density `density`.
    #[must_use]
    pub fn ballast_mass(&self, density: KilogramsPerCubicMeter) -> Kilograms {
        Kilograms::new(self.ballast * self.torus.value() * density.value())
    }

    /// The air's absolute pressure `m R T / V`.
    #[must_use]
    pub fn pressure(air: Kilograms, temperature: Kelvin, volume: CubicMeters) -> Pascals {
        Pascals::new(air.value().max(0.0) * R_AIR * temperature.value() / volume.value().max(LEAST))
    }

    /// The air mass that stands at gauge pressure `gauge` in `volume` at `temperature`.
    #[must_use]
    pub fn fill(gauge: Pascals, temperature: Kelvin, volume: CubicMeters) -> Kilograms {
        let t = temperature.value();
        if t.is_nan() || t <= 0.0 {
            return Kilograms::new(0.0);
        }
        Kilograms::new((gauge.value() + ATMOSPHERE.value()).max(0.0) * volume.value().max(0.0) / (R_AIR * t))
    }

    /// The gauge pressure: the absolute less the atmosphere, never below zero.
    #[must_use]
    pub fn gauge(absolute: Pascals) -> Pascals {
        Pascals::new((absolute.value() - ATMOSPHERE.value()).max(0.0))
    }
}
