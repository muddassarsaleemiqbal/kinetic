//! Glycol brake fluid drawing water through hoses and seals, and its boiling point falling with it
//! (`damage-wear-wear-faults.md` §2.2).
//!
//! FMVSS 116 (49 CFR 571.116) sets each grade's dry and wet equilibrium reflux boiling points, the wet point at the
//! water a humidified sample takes up, about 3.7 %. The boiling point falls linearly between the two. The water
//! approaches 4 % exponentially, w(t) = 4 % − (4 % − w₀) e^(−t/τ), with τ set so that new fluid holds 3.7 % after
//! three years, the service interval makers give; an exponential makes a seasonal skip agree with many short soaks.

use kn_math::det;
use kn_units::{DeltaKelvin, Kelvin, Seconds};

/// The water a sample holds at its wet boiling point.
pub const WET_WATER: f64 = 0.037;

/// The water a fluid in service tends to.
const SATURATION: f64 = 0.04;

/// One Julian year.
const YEAR: f64 = 31_557_600.0;

/// A brake fluid grade's FMVSS 116 boiling points, in °C.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Grade {
    /// DOT 3: 205 °C dry, 140 °C wet.
    Dot3,
    /// DOT 4: 230 °C dry, 155 °C wet.
    Dot4,
    /// DOT 5.1: 260 °C dry, 180 °C wet.
    Dot51,
}

impl Grade {
    /// The dry and wet boiling points, in °C.
    const fn points(self) -> (f64, f64) {
        match self {
            Self::Dot3 => (205.0, 140.0),
            Self::Dot4 => (230.0, 155.0),
            Self::Dot51 => (260.0, 180.0),
        }
    }
}

/// The fluid in one brake circuit.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BrakeFluid {
    /// The grade.
    pub grade: Grade,
    /// The water it holds, as a mass fraction.
    pub water: f64,
}

impl BrakeFluid {
    /// Fresh, dry fluid.
    #[must_use]
    pub const fn fresh(grade: Grade) -> Self {
        Self { grade, water: 0.0 }
    }

    /// The time constant τ of the water uptake.
    #[must_use]
    pub fn uptake() -> Seconds {
        Seconds::new(3.0 * YEAR / det::ln(SATURATION / (SATURATION - WET_WATER)))
    }

    /// Takes up water for `elapsed` in service.
    pub fn soak(&mut self, elapsed: Seconds) {
        let keep = det::exp(-elapsed.value().max(0.0) / Self::uptake().value());
        self.water = SATURATION - (SATURATION - self.water) * keep;
    }

    /// The boiling point at the water held.
    #[must_use]
    pub fn boiling_point(&self) -> Kelvin {
        let (dry, wet) = self.grade.points();
        let celsius = dry - (dry - wet) * self.water.max(0.0) / WET_WATER;
        Kelvin::from_celsius(celsius).unwrap_or(Kelvin::ABSOLUTE_ZERO)
    }

    /// How far the fluid stands above its boiling point, zero below it: the superheat that turns into vapour.
    #[must_use]
    pub fn superheat(&self, temperature: Kelvin) -> DeltaKelvin {
        DeltaKelvin::new((temperature.value() - self.boiling_point().value()).max(0.0))
    }

    /// Whether the fluid boils at this temperature.
    #[must_use]
    pub fn boils(&self, temperature: Kelvin) -> bool {
        temperature.value() >= self.boiling_point().value()
    }
}
