//! An overcurrent relay with a dependent time (IEC 60255-151, annex A): it trips after `t = d · k / (M^α − 1)` at a steady multiple `M` of its
//! pickup, or `d` the time dial, and at once over its instantaneous setting. What it has counted grows by `dt / t(M)` and falls back at the
//! standard's reset time under its pickup.
//!
//! A **second-harmonic restraint** holds it while the current's second harmonic is more than a share of its fundamental: a transformer's
//! inrush looks like a short circuit to it but for that.

use kn_units::{Amps, Seconds};

/// How its time depends on the current: `k`, s, `α` (IEC 60255-151, table A.1) and the reset time, s, which makers print
/// with those curves as 9.7, 43.2 and 58.2 (GE T60 manual, table 5-33; BS 142). They were 12.1, 21.6 and 29.1, of
/// which the last two are IEEE C37.112's, for its own very and extremely inverse curves.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Dependence {
    /// Curve A, standard inverse.
    Standard,
    /// Curve B, very inverse.
    Very,
    /// Curve C, extremely inverse.
    Extremely,
}

impl Dependence {
    const fn law(self) -> (f64, f64, f64) {
        match self {
            Self::Standard => (0.14, 0.02, 9.7),
            Self::Very => (13.5, 1.0, 43.2),
            Self::Extremely => (80.0, 2.0, 58.2),
        }
    }

    /// The time it takes at `multiple` of the pickup on a dial of `dial`; `None` at or under the pickup.
    #[must_use]
    pub fn time(self, multiple: f64, dial: f64) -> Option<Seconds> {
        let (k, alpha, _) = self.law();
        (multiple > 1.0).then(|| Seconds::new(dial * k / (kn_math::det::pow(multiple, alpha) - 1.0)))
    }

    /// How long a full count takes to run back at `multiple` under the pickup.
    fn back(self, multiple: f64, dial: f64) -> f64 {
        let (_, _, reset) = self.law();
        dial * reset / kn_math::det::max(1.0 - multiple * multiple, 1e-6)
    }
}

/// An overcurrent relay.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Relay {
    /// Its curve, pickup and time dial.
    pub curve: Dependence,
    /// The current it starts to count at.
    pub pickup: Amps,
    /// Its time dial.
    pub dial: f64,
    /// The current it trips at without counting, if that is set.
    pub instantaneous: Option<Amps>,
    /// The share of second harmonic in the fundamental that holds it, if that is on.
    pub restraint: Option<f64>,
    count: f64,
    held: bool,
}

impl Relay {
    /// A relay with nothing counted.
    #[must_use]
    pub const fn new(
        curve: Dependence,
        pickup: Amps,
        dial: f64,
        instantaneous: Option<Amps>,
        restraint: Option<f64>,
    ) -> Self {
        Self { curve, pickup, dial, instantaneous, restraint, count: 0.0, held: false }
    }

    /// How far it has counted, 0 to 1.
    #[must_use]
    pub const fn count(&self) -> f64 {
        self.count
    }

    /// Whether the second harmonic holds it.
    #[must_use]
    pub const fn held(&self) -> bool {
        self.held
    }

    /// Forgets its count.
    pub const fn reset(&mut self) {
        self.count = 0.0;
        self.held = false;
    }

    /// Goes on by `dt` with `current`, whose second harmonic is `second`; says whether it trips.
    pub fn step(&mut self, current: Amps, second: Amps, dt: Seconds) -> bool {
        let multiple = current.value().abs() / kn_math::det::max(self.pickup.value(), 1e-9);
        self.held = multiple > 1.0 && self.restraint.is_some_and(|r| second.value() > r * current.value().abs());
        if self.held {
            return false;
        }
        if self.instantaneous.is_some_and(|i| current.value().abs() >= i.value()) {
            self.count = 1.0;
            return true;
        }
        let by = match self.curve.time(multiple, self.dial) {
            Some(t) => dt.value() / t.value(),
            None => -dt.value() / self.curve.back(multiple, self.dial),
        };
        self.count = kn_math::det::clamp(self.count + by, 0.0, 1.0);
        self.count >= 1.0 - 1e-12
    }
}

#[cfg(test)]
mod tests {
    use kn_units::{Amps, Seconds};

    use super::{Dependence, Relay};

    const DT: Seconds = Seconds::new(1.0 / 240.0);

    /// The standard's formula at two, five and ten times its pickup by hand: 10.03, 4.28 and 2.97 s; 13.5, 3.375 and 1.5; 26.7, 3.33, 0.81.
    #[test]
    fn its_times_are_the_standards() {
        let rows = [
            (Dependence::Standard, [10.03, 4.28, 2.97]),
            (Dependence::Very, [13.5, 3.375, 1.5]),
            (Dependence::Extremely, [26.67, 3.333, 0.808]),
        ];
        for (curve, times) in rows {
            for (multiple, want) in [2.0, 5.0, 10.0].into_iter().zip(times) {
                let mut r = Relay::new(curve, Amps::new(100.0), 1.0, None, None);
                let mut t = 0.0;
                while !r.step(Amps::new(100.0 * multiple), Amps::ZERO, DT) {
                    t += DT.value();
                }
                assert!((t - want).abs() < 0.01 * want + 0.01, "{curve:?} at {multiple}: {t} for {want}");
            }
        }
    }

    /// Half counted and let go at nothing it is back in half its reset time; over its instantaneous setting it trips at once, unless the
    /// current is an inrush by its second harmonic.
    #[test]
    fn it_forgets_and_it_is_held() {
        let dial = 0.1;
        let mut r = Relay::new(Dependence::Very, Amps::new(100.0), dial, Some(Amps::new(1_000.0)), Some(0.15));
        while r.count() < 0.5 {
            assert!(!r.step(Amps::new(200.0), Amps::ZERO, DT));
        }
        let mut t = 0.0;
        while r.count() > 0.0 {
            r.step(Amps::ZERO, Amps::ZERO, DT);
            t += DT.value();
        }
        assert!((t - 0.5 * dial * 43.2).abs() < 0.02, "{t}");
        assert!(!r.step(Amps::new(1_200.0), Amps::new(300.0), DT) && r.held());
        assert!(r.step(Amps::new(1_200.0), Amps::new(20.0), DT) && !r.held());
    }
}
