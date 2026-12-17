//! A VFD's constant `V/f` law (Hughes & Drury, *Electric Motors and Drives*, 5th ed., §8.2; IEC 61800-2): the output
//! voltage rises in proportion to frequency, from a low-speed boost that makes up the stator's `I R₁` drop, up to rated
//! voltage at the base frequency, and stays there above it (field weakening):
//! `V = V_boost + (V_rated − V_boost) · min(f / f_base, 1)`.

use kn_units::{Hertz, Volts};

/// A constant `V/f` law.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct VfLaw {
    /// Rated line-to-line voltage, reached at the base frequency.
    pub rated: Volts,
    /// The base frequency (the motor's rated frequency).
    pub base: Hertz,
    /// The line-to-line voltage at zero frequency.
    pub boost: Volts,
}

impl VfLaw {
    /// The line-to-line voltage it puts out at `frequency`.
    #[must_use]
    pub fn voltage(&self, frequency: Hertz) -> Volts {
        let base = kn_math::det::max(self.base.value(), 1e-9);
        let share = kn_math::det::min(frequency.value().abs() / base, 1.0);
        Volts::new(self.boost.value() + (self.rated.value() - self.boost.value()) * share)
    }
}

#[cfg(test)]
mod tests {
    use kn_units::{Hertz, Volts};

    use super::VfLaw;

    /// AC-07's drive: 400 V at 50 Hz, no boost, gives 200 V at 25 Hz (the motor's half lives in `kn-net-ac`);
    /// with a 20 V boost it gives 210 V there, and 400 V at and above base.
    #[test]
    fn the_law_gives_ac07s_voltage_and_holds_rated_above_base() {
        let plain = VfLaw { rated: Volts::new(400.0), base: Hertz::new(50.0), boost: Volts::ZERO };
        assert!((plain.voltage(Hertz::new(25.0)).value() - 200.0).abs() < 1e-12);
        let boosted = VfLaw { boost: Volts::new(20.0), ..plain };
        assert!((boosted.voltage(Hertz::new(25.0)).value() - 210.0).abs() < 1e-12);
        assert!((boosted.voltage(Hertz::new(50.0)).value() - 400.0).abs() < 1e-12);
        assert!((boosted.voltage(Hertz::new(80.0)).value() - 400.0).abs() < 1e-12);
    }
}
