//! A generator's voltage and frequency relays (`machines-electric.md` §4.3): each a bound and how long it may be passed.
//!
//! - **Over-voltage** (ANSI device 59): a regulator that has lost its sensing lead, or a stuck exciter, drives the field
//!   to its ceiling and everything on the bus with it. A little over it waits out; far over it does not wait.
//! - **Under-voltage** (27): a bus dragged down by more than it can carry, or an exciter with nothing left.
//! - **Over- and under-frequency** (81): a governor that has run away, or an engine that cannot hold its load.
//!
//! The bounds are estimates outside ISO 8528-5's class G2 (a load step may take the frequency to −10 % and +12 % and the
//! voltage to −20 % and +25 % for a few seconds), at the times IEEE Std C37.102 gives.

use kn_units::Seconds;

use super::Trip;

/// A bound, per unit of rated, and how long it may be passed.
type Bound = (f64, Seconds);

/// The relays' bounds.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Limits {
    /// Voltage a little over, and far over.
    pub over_volts: [Bound; 2],
    /// Voltage under.
    pub under_volts: Bound,
    /// Frequency over.
    pub over_hertz: Bound,
    /// Frequency under.
    pub under_hertz: Bound,
}

impl Limits {
    /// A diesel set's: 110 % for 10 s, 130 % for 0.1 s; 80 % for 5 s; 112 % for 1 s; 90 % for 5 s.
    pub const DIESEL: Self = Self {
        over_volts: [(1.1, Seconds::new(10.0)), (1.3, Seconds::new(0.1))],
        under_volts: (0.8, Seconds::new(5.0)),
        over_hertz: (1.12, Seconds::new(1.0)),
        under_hertz: (0.9, Seconds::new(5.0)),
    };
}

/// The relays.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bounds {
    limits: Limits,
    /// How long each bound has been passed, s, in the order they are read.
    passed: [f64; 5],
    tripped: Option<Trip>,
}

impl Bounds {
    /// Relays of `limits`, not tripped.
    #[must_use]
    pub const fn new(limits: Limits) -> Self {
        Self { limits, passed: [0.0; 5], tripped: None }
    }

    /// Which tripped, until [`Self::reset`].
    #[must_use]
    pub const fn tripped(&self) -> Option<Trip> {
        self.tripped
    }

    /// Resets them.
    pub const fn reset(&mut self) {
        *self = Self::new(self.limits);
    }

    /// Reads a step of `dt` of its terminals' voltage and frequency, both per unit. Which trips its breaker, from the step
    /// it trips on.
    pub fn step(&mut self, volts: f64, hertz: f64, dt: Seconds) -> Option<Trip> {
        if self.tripped.is_some() {
            return self.tripped;
        }
        let Limits { over_volts: [slow, fast], under_volts, over_hertz, under_hertz } = self.limits;
        let seen = [
            (volts > fast.0, fast.1, Trip::OverVoltage),
            (volts > slow.0, slow.1, Trip::OverVoltage),
            (volts < under_volts.0, under_volts.1, Trip::UnderVoltage),
            (hertz > over_hertz.0, over_hertz.1, Trip::OverFrequency),
            (hertz < under_hertz.0, under_hertz.1, Trip::UnderFrequency),
        ];
        for (passed, (over, most, why)) in self.passed.iter_mut().zip(seen) {
            *passed = if over { *passed + dt.value() } else { 0.0 };
            if *passed >= most.value() && self.tripped.is_none() {
                self.tripped = Some(why);
            }
        }
        self.tripped
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: Seconds = Seconds::new(1.0 / 240.0);

    /// When it trips held at `volts` and `hertz`, s, within a minute, and on what.
    fn trips(volts: f64, hertz: f64) -> Option<(f64, Trip)> {
        let mut b = Bounds::new(Limits::DIESEL);
        (1..240_u32 * 60).find_map(|n| b.step(volts, hertz, DT).map(|t| (f64::from(n) / 240.0, t)))
    }

    /// Each bound at its own time, and none for what a class G2 set may do; a dip that recovers starts the count again.
    #[test]
    fn each_bound_trips_at_its_time() {
        let near = |got: Option<(f64, Trip)>, at: f64, why: Trip| {
            assert!(got.is_some_and(|(t, w)| (t - at).abs() < 0.01 && w == why), "{got:?}");
        };
        assert_eq!(trips(1.0, 1.0), None);
        assert_eq!(trips(1.05, 0.95), None);
        near(trips(1.15, 1.0), 10.0, Trip::OverVoltage);
        near(trips(1.6, 1.0), 0.1, Trip::OverVoltage);
        near(trips(0.5, 1.0), 5.0, Trip::UnderVoltage);
        near(trips(1.0, 1.15), 1.0, Trip::OverFrequency);
        near(trips(1.0, 0.85), 5.0, Trip::UnderFrequency);
        let mut b = Bounds::new(Limits::DIESEL);
        for n in 0..240 * 20 {
            let volts = if n % 960 == 0 { 1.0 } else { 0.7 };
            assert_eq!(b.step(volts, 1.0, DT), None);
        }
    }
}
