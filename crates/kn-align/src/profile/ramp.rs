//! A quantity stationed along a plan, linear between stations.

use kn_units::{Meters, Quantity};
use serde::{Deserialize, Serialize};

/// Values at stations, rising strictly along the plan; held at the first before it and at the last after it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Ramp<Q> {
    points: Vec<(Meters, Q)>,
}

impl<Q: Quantity> Ramp<Q> {
    /// From `points`; `None` when there are none, or their stations do not rise strictly or are not finite.
    #[must_use]
    pub fn new(points: Vec<(Meters, Q)>) -> Option<Self> {
        if points.is_empty() || points.iter().any(|(s, _)| !s.value().is_finite()) {
            return None;
        }
        if points.windows(2).any(|w| matches!(w, [a, b] if b.0.value() <= a.0.value())) {
            return None;
        }
        Some(Ramp { points })
    }

    /// One value everywhere.
    #[must_use]
    pub fn constant(value: Q) -> Self {
        Ramp { points: vec![(Meters::new(0.0), value)] }
    }

    /// The value at station `station`.
    #[must_use]
    pub fn at(&self, station: Meters) -> Q {
        let s = station.value();
        let after = self.points.partition_point(|(p, _)| p.value() <= s);
        let below = self.points.get(after.saturating_sub(1));
        let above = self.points.get(after);
        match (below, above) {
            (Some(&(s0, v0)), Some(&(s1, v1))) if after > 0 => {
                let f = (s - s0.value()) / (s1.value() - s0.value());
                v0 + (v1 - v0) * f
            }
            (_, Some(&(_, v1))) if after == 0 => v1,
            (Some(&(_, v0)), _) => v0,
            _ => Q::ZERO,
        }
    }
}
