//! A residual-current device's law (IEC 61008-1 for RCCBs, IEC 61009-1 for RCBOs, the same times): it measures the
//! phasor sum of the currents in all its poles, which is zero while every ampere that goes out comes back through it,
//! and opens when what leaks to earth reaches its rated residual operating current `IΔn`.
//!
//! IEC 61008-1 (section 5.3.12) lets a device operate anywhere between 0.5 `IΔn` (it must not below) and `IΔn` (it
//! must at); this law operates at the band's middle, 0.75 `IΔn`, as the breakers' magnetic releases sit at their
//! band's middle ([`crate::Curve::magnetic`]). Its times are inside Table 1's:
//!
//! - general type, maximum break time 0.3 s at `IΔn`, 0.15 s at 2 `IΔn` and 0.04 s at 5 `IΔn` and above: this law
//!   breaks in 20 ms at any residual past its pickup, an ordinary device's mechanism time (a stepped network opens it
//!   in the step that reaches 20 ms, so within 0.04 s at a 60 Hz step);
//! - type S (time-delayed for selectivity), maximum break 0.5, 0.2 and 0.15 s and minimum non-actuating 0.13, 0.06 and
//!   0.05 s at 1, 2 and 5 `IΔn`: this law breaks in 0.2 s below 2 `IΔn`, 0.1 s below 5 `IΔn` and 0.08 s above.
//!
//! The waveform types (AC, A, F, B: which residuals besides a sinusoid it senses) do not arise in a phasor network,
//! where every residual is a sinusoid at the network's frequency; a type B device's 30 mA, as validation's AC-12 asks
//! for, is this law at 30 mA.

use kn_units::{Amps, Seconds};

/// Where the law operates, as a fraction of `IΔn` (IEC 61008-1 section 5.3.12's 0.5 to 1, at its middle).
pub const PICKUP: f64 = 0.75;

/// Whether a device breaks at once or waits, for selectivity, for one downstream of it to clear first.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Delay {
    /// General type: no intentional delay.
    General,
    /// Type S: time-delayed (IEC 61008-1 Table 1).
    Selective,
}

/// A residual-current device's law (see the module's notes).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Residual {
    /// The rated residual operating current `IΔn` (30 mA for a socket or a person; 100 or 300 mA against fire).
    pub rated: Amps,
    /// General or time-delayed.
    pub delay: Delay,
}

impl Residual {
    /// A general-type device of `IΔn` = `rated`.
    #[must_use]
    pub const fn general(rated: Amps) -> Self {
        Self { rated, delay: Delay::General }
    }

    /// A time-delayed (type S) device of `IΔn` = `rated`.
    #[must_use]
    pub const fn selective(rated: Amps) -> Self {
        Self { rated, delay: Delay::Selective }
    }

    /// The residual as a multiple of `IΔn` (a device rated at nothing reads every residual as far past it).
    #[must_use]
    pub fn multiple(&self, residual: Amps) -> f64 {
        let rated = self.rated.value();
        if rated > 0.0 { residual.value().abs() / rated } else { f64::INFINITY }
    }

    /// How long `residual` must flow before the device breaks; `None` below its pickup.
    #[must_use]
    pub fn time(&self, residual: Amps) -> Option<Seconds> {
        let m = self.multiple(residual);
        (m >= PICKUP).then(|| {
            Seconds::new(match self.delay {
                Delay::General => 0.02,
                Delay::Selective if m < 2.0 => 0.2,
                Delay::Selective if m < 5.0 => 0.1,
                Delay::Selective => 0.08,
            })
        })
    }
}

#[cfg(test)]
mod tests;
