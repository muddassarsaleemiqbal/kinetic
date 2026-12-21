//! One metal layer's wall loss by ISO 9224:2012's power law, d = r_corr · t^B.
//!
//! With the atmosphere changing, the law is path-dependent, so a layer keeps only its loss and grows it by
//! equivalent age: the age at which the present atmosphere would have caused the loss it has, then that age plus the
//! time just passed. A stretch at one rate is then exact in one step or in a million, and a time skip taken a
//! season at a time equals the live ticks it replaces (`damage-wear-wear-faults.md` §5.3).

use kn_math::det;
use kn_units::Meters;

/// ISO 9224's time exponent for carbon steel, B₁.
pub const STEEL_EXPONENT: f64 = 0.523;

/// ISO 9224's time exponent for zinc, B₁.
pub const ZINC_EXPONENT: f64 = 0.813;

/// A Julian year, in seconds: the time unit of ISO 9223 and 9224.
pub const YEAR: f64 = 31_557_600.0;

/// One corroding layer.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Layer {
    /// The power law's time exponent.
    pub exponent: f64,
    /// The thickness lost so far, in metres.
    loss: f64,
}

impl Layer {
    /// A fresh layer with this time exponent.
    #[must_use]
    pub const fn new(exponent: f64) -> Self {
        Self { exponent, loss: 0.0 }
    }

    /// The thickness lost so far.
    #[must_use]
    pub const fn loss(&self) -> Meters {
        Meters::new(self.loss)
    }

    /// The equivalent age, in years, at a first-year loss of `rate` metres.
    fn age(&self, rate: f64) -> f64 {
        det::pow(self.loss / rate, 1.0 / self.exponent)
    }

    /// Grows the loss by `years` at a first-year loss of `rate` metres.
    pub fn grow(&mut self, years: f64, rate: f64) {
        if rate > 0.0 && years > 0.0 {
            self.loss = rate * det::pow(self.age(rate) + years, self.exponent);
        }
    }

    /// The years until the loss reaches `target` metres at a first-year loss of `rate`; infinite if never.
    #[must_use]
    pub fn years_to(&self, target: f64, rate: f64) -> f64 {
        if self.loss >= target {
            0.0
        } else if rate > 0.0 {
            det::pow(target / rate, 1.0 / self.exponent) - self.age(rate)
        } else {
            f64::INFINITY
        }
    }
}
