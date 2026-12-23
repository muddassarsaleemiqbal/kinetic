//! Glycol brake fluid drawing water through hoses and seals, and its boiling point falling with it
//! (`damage-wear-wear-faults.md` §2.2).
//!
//! FMVSS 116 (49 CFR 571.116) sets each grade's dry and wet equilibrium reflux boiling points, the wet point at the
//! water a humidified sample takes up, about 3.7 %. The boiling point falls linearly between the two. The water
//! approaches 4 % exponentially, w(t) = 4 % − (4 % − w₀) e^(−t/τ), with τ set so that new fluid holds 3.7 % after
//! three years, the service interval makers give; an exponential makes a seasonal skip agree with many short soaks.
//!
//! That is in temperate air, taken as 15 °C and 70 % damp. In any other ([`BrakeFluid::soak_in`]) the water comes through the hoses' rubber as the
//! difference of vapour pressure across it drives it, `φ p_sat` outside and inside what the fluid gives off, which rises with the water it holds (a
//! linear isotherm through 4 % at 70 %). So the fluid tends to `4 % φ / 0.7`, and gets there faster as `p_sat` is higher: a sauna wets it in months, a
//! desert half dries it, frost all but stops it. The rubber's own permeability is held constant (**chosen**: a few kJ/mol, against the vapour
//! pressure's 44). Kuwait's cars bear it out: at 30 to 36 % humidity 22 of them 7 to 17 years old, their fluid never changed, held 1 to 3.5 % and
//! 2.05 % on average (PAAET's survey, "The effect of Kuwait climate on the automotive brake fluids"), against 1.9 % here.

use kn_math::det;
use kn_units::{DeltaKelvin, Kelvin, Pascals, Seconds};

/// The water a sample holds at its wet boiling point.
pub const WET_WATER: f64 = 0.037;

/// The water a fluid in service tends to.
const SATURATION: f64 = 0.04;

/// The air those come from: its share of saturation, and the saturation pressure at its 15 °C, Pa.
const TEMPERATE: (f64, f64) = (0.70, 1_705.0);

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

    /// Takes up water for `elapsed` in service in temperate air.
    pub fn soak(&mut self, elapsed: Seconds) {
        let (damp, saturation) = TEMPERATE;
        self.soak_in(elapsed, damp, Pascals::new(saturation));
    }

    /// Takes up water, or gives it off, for `elapsed` in air at `humidity` of its `saturation` pressure, 0 to 1.
    pub fn soak_in(&mut self, elapsed: Seconds, humidity: f64, saturation: Pascals) {
        let (damp, temperate) = TEMPERATE;
        let tends = SATURATION * humidity.clamp(0.0, 1.0) / damp;
        let rate = saturation.value().max(0.0) / temperate / Self::uptake().value();
        self.water = tends - (tends - self.water) * det::exp(-elapsed.value().max(0.0) * rate);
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
