//! Insulation ageing by IEC 60085's Arrhenius form: rated life L₀ at the thermal class T_class, halving every ΔT½,
//! so L(T) = L₀ exp(B (1/T − 1/T_class)) with B = ln 2 · T_class (T_class + ΔT½) / ΔT½ (the Montsinger rule made
//! exact at T_class and T_class + ΔT½). Each second at T consumes 1 / L(T). Insulation resistance falls
//! exponentially with the consumed life, from 500 MΩ new to 1 MΩ at the end, where it breaks down to a short
//! (`damage-wear-wear-faults.md` §2.9).

use kn_math::det;
use kn_units::{DeltaKelvin, Kelvin, Ohms, Seconds};

/// The insulation resistance when new.
const NEW: f64 = 500e6;

/// The insulation resistance at the end of its life.
const SPENT: f64 = 1e6;

/// Insulation of one thermal class.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Insulation {
    /// The thermal class's temperature.
    pub class: Kelvin,
    /// The rated life at the class temperature.
    pub rated: Seconds,
    /// The rise that halves the life.
    pub halving: DeltaKelvin,
    /// The share of the life consumed.
    consumed: f64,
}

impl Insulation {
    /// New insulation rated 20,000 h at its class temperature, halving every 10 K.
    #[must_use]
    pub fn class(celsius: f64) -> Self {
        Self {
            class: Kelvin::from_celsius(celsius).unwrap_or(Kelvin::STANDARD_AMBIENT),
            rated: Seconds::new(20_000.0 * 3600.0),
            halving: DeltaKelvin::new(10.0),
            consumed: 0.0,
        }
    }

    /// The Arrhenius constant B, in kelvin.
    #[must_use]
    pub fn activation(&self) -> f64 {
        let class = self.class.value();
        core::f64::consts::LN_2 * class * (class + self.halving.value()) / self.halving.value()
    }

    /// The life at a steady temperature.
    #[must_use]
    pub fn life(&self, temperature: Kelvin) -> Seconds {
        let inverse = 1.0 / temperature.value().max(1.0) - 1.0 / self.class.value();
        Seconds::new(self.rated.value() * det::exp(self.activation() * inverse))
    }

    /// Ages `step` at this temperature.
    pub fn age(&mut self, step: Seconds, temperature: Kelvin) {
        self.consumed += step.value().max(0.0) / self.life(temperature).value();
    }

    /// The share of the life consumed.
    #[must_use]
    pub const fn consumed(&self) -> f64 {
        self.consumed
    }

    /// Whether it has broken down into a short.
    #[must_use]
    pub fn broken_down(&self) -> bool {
        self.consumed >= 1.0
    }

    /// The insulation resistance, as an insulation tester reads it.
    #[must_use]
    pub fn resistance(&self) -> Ohms {
        Ohms::new(NEW * det::pow(SPENT / NEW, self.consumed.clamp(0.0, 1.0)))
    }
}
