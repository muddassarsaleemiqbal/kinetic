//! A VFD's constant `V/f` law (Hughes & Drury, *Electric Motors and Drives*, 5th ed., §8.2; IEC 61800-2): the output
//! voltage rises in proportion to frequency, from a low-speed boost that makes up the stator's `I R₁` drop, up to rated
//! voltage at the base frequency, and stays there above it (field weakening):
//! `V = V_boost + (V_rated − V_boost) · min(f / f_base, 1)`.
//!
//! On that law a loaded motor turns its slip under the field. Slip compensation raises the output frequency by what the
//! slip should be: on a constant flux it goes with the torque, which the drive knows from the power it puts into the motor
//! over the field's speed, `f_slip = f_slip,rated · T / T_rated` (Hughes & Drury §8.3). Fed back on itself, so filtered.

use kn_units::{Hertz, NewtonMeters, Seconds, Volts, Watts};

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

/// The most slip it makes up, a multiple of the rated.
const MOST: f64 = 1.5;

/// A scalar drive's slip compensation.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlipCompensation {
    /// The motor's slip frequency at its rated torque.
    pub rated: Hertz,
    /// Its rated torque.
    pub torque: NewtonMeters,
    /// Its pole pairs.
    pub pole_pairs: f64,
    /// The filter's time constant.
    pub lag: Seconds,
    /// The slip frequency added now, Hz.
    added: f64,
}

impl SlipCompensation {
    /// Compensation for a motor of `pole_pairs` slipping `rated` at `torque`, through a filter of `lag`.
    #[must_use]
    pub const fn new(rated: Hertz, torque: NewtonMeters, pole_pairs: f64, lag: Seconds) -> Self {
        Self { rated, torque, pole_pairs, lag, added: 0.0 }
    }

    /// The frequency to put out for a set speed of `set`, `across` having crossed the motor's air gap at `now` over the
    /// last step of `dt`.
    pub fn output(&mut self, set: Hertz, (across, now): (Watts, Hertz), dt: Seconds) -> Hertz {
        let field = 2.0 * core::f64::consts::PI * kn_math::det::max(now.value(), 1.0) / self.pole_pairs;
        let share = across.value() / field / kn_math::det::max(self.torque.value(), 1e-9);
        let want = self.rated.value() * kn_math::det::clamp(share, -MOST, MOST);
        self.added += (want - self.added) * dt.value() / (self.lag.value() + dt.value());
        Hertz::new(set.value() + self.added)
    }
}

#[cfg(test)]
mod tests {
    use kn_units::{Hertz, NewtonMeters, Seconds, Volts, Watts};

    use super::{SlipCompensation, VfLaw};

    /// AC-04's motor, 1.4 Hz of slip at 82.4 N·m: at 25 Hz a field of 78.5 rad/s giving 6,472 W is that torque, and the
    /// output comes to 26.4 Hz; unloaded, back to 25.
    #[test]
    fn slip_is_made_up_by_the_torque() {
        let mut c = SlipCompensation::new(Hertz::new(1.4), NewtonMeters::new(82.4), 2.0, Seconds::new(0.1));
        let (set, dt) = (Hertz::new(25.0), Seconds::new(1.0 / 240.0));
        let mut settle = |watts_at: f64| {
            let mut f = set;
            for _ in 0..480 {
                f = c.output(set, (Watts::new(watts_at * core::f64::consts::PI * f.value()), f), dt);
            }
            f.value()
        };
        assert!((settle(82.4) - 26.4).abs() < 1e-6 && (settle(0.0) - 25.0).abs() < 1e-6);
        assert!((settle(1e4) - 27.1).abs() < 1e-6, "no more than half as much again");
    }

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
