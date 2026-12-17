//! The rail fastening's lateral give, and the gauge it leaves widened.
//!
//! The fastening is an elastic–perfectly plastic spring of stiffness `k` and yield load `Y_s`, updated by the
//! one-dimensional return mapping (Simo and Hughes, *Computational Inelasticity*, 1998, §1.2): the trial force
//! `k (u − u_p)` is kept if it is within `±Y_s`, and otherwise held at the yield load while the excess becomes permanent
//! set `u_p`. The set widens the gauge; past [`DROP`] the inner wheel falls into the four-foot (`rail.md` §4.1).

use kn_units::{Meters, Newtons, NewtonsPerMeter};

/// The gauge widening at which a wheel drops off its rail.
pub const DROP: Meters = Meters::new(0.035);

/// One stretch of rail fastening.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fastening {
    /// Its lateral stiffness.
    pub stiffness: NewtonsPerMeter,
    /// Its lateral yield load (`150–250 kN` concrete sleepers, `55–85 kN` aged timber).
    pub yield_load: Newtons,
    /// Its permanent set, outwards.
    pub set: Meters,
}

impl Fastening {
    /// The fastening's force at outward deflection `deflection`, yielding where it must.
    pub fn load(&mut self, deflection: Meters) -> Newtons {
        let (k, cap) = (self.stiffness.value(), self.yield_load.value().abs());
        let trial = k * (deflection.value() - self.set.value());
        if trial.abs() <= cap || k.is_nan() || k <= 0.0 {
            return Newtons::new(trial);
        }
        let held = cap.copysign(trial);
        self.set = Meters::new(self.set.value() + (trial - held) / k);
        Newtons::new(held)
    }

    /// Whether the set has widened the gauge enough to drop a wheel.
    #[must_use]
    pub fn dropped(&self) -> bool {
        self.set.value() >= DROP.value()
    }
}
