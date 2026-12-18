//! A meter on a live port (`person-motion-interaction.md` §3.4; IEC 61010): the meter's input resistance closes a
//! path across the port, and it reads the voltage across that resistance.
//!
//! Across a source of open-circuit voltage `V` and internal resistance `R_s` (the network's Thevenin equivalent at
//! the port), a meter of input resistance `R_in` reads `V R_in / (R_in + R_s)`: a 10 MΩ digital meter on a 12.72 V
//! lamp circuit reads it within a part in a million. A pressure gauge on a test point reads the network's pressure
//! there; its own small flow is the network's to take.

use kn_units::{Ohms, Volts};

/// A digital meter's input resistance on its voltage range (§3.4's 10 MΩ).
pub const INPUT: Ohms = Ohms::new(10.0e6);

/// What a meter of input resistance `input` reads across a source `open` with internal resistance `source`.
#[must_use]
pub fn reading(open: Volts, source: Ohms, input: Ohms) -> Volts {
    let total = input.value() + source.value();
    if total <= 0.0 {
        return Volts::new(0.0);
    }
    Volts::new(open.value() * input.value() / total)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 10 MΩ meter on a 12.72 V source of 0.05 Ω reads 12.72 V within 0.1 %.
    #[test]
    fn reads_a_battery() {
        let v = reading(Volts::new(12.72), Ohms::new(0.05), INPUT).value();
        assert!((v / 12.72 - 1.0).abs() < 1e-3, "{v}");
    }
}
