//! The table built once, and read by interpolation.

use core::f64::consts::PI;

use kn_units::{Meters, Radians};
use libm::sin;

use super::solve::{Contact, Entry, Pair, Sides};

/// The widest shift tabulated, either way.
const WIDEST: f64 = 0.015;
/// Intervals across the table: 128 entries less one.
const INTERVALS: f64 = 127.0;
/// Trapezoid points over one period for the conicity.
const PERIOD: f64 = 256.0;

/// The contact geometry of a pair of profiles against the wheelset's shift.
#[derive(Clone, Debug, PartialEq)]
pub struct ContactTable {
    entries: Vec<Entry>,
}

impl ContactTable {
    /// The table for `pair`, `None` where some shift in ±15 mm finds no contact on both wheels.
    #[must_use]
    pub fn new(pair: &Pair) -> Option<Self> {
        let sides = Sides::new(pair);
        let mut entries = Vec::new();
        let mut i = 0.0;
        while i <= INTERVALS {
            entries.push(sides.solve(-WIDEST + 2.0 * WIDEST * i / INTERVALS)?);
            i += 1.0;
        }
        Some(ContactTable { entries })
    }

    /// The widest shift either way that the table covers.
    #[must_use]
    pub fn reach(&self) -> Meters {
        Meters::new(WIDEST)
    }

    /// The entries, from the widest shift to the right to the widest to the left.
    #[must_use]
    pub fn entries(&self) -> &[Entry] {
        &self.entries
    }

    /// The geometry at shift `y`, held at the table's ends; each contact's second place is the nearer entry's.
    #[must_use]
    pub fn at(&self, y: Meters) -> Entry {
        let f = ((y.value().clamp(-WIDEST, WIDEST) + WIDEST) / (2.0 * WIDEST) * INTERVALS).clamp(0.0, INTERVALS);
        let (mut index, mut base) = (0usize, 0.0);
        while base + 1.0 <= f && base + 1.0 < INTERVALS {
            index += 1;
            base += 1.0;
        }
        let a = self.entries.get(index).copied().unwrap_or_default();
        let b = self.entries.get(index + 1).copied().unwrap_or(a);
        let t = f - base;
        let mix = |p: f64, q: f64| p + (q - p) * t;
        let side = |p: Contact, q: Contact| Contact {
            across: Meters::new(mix(p.across.value(), q.across.value())),
            angle: Radians::new(mix(p.angle.value(), q.angle.value())),
            radius: Meters::new(mix(p.radius.value(), q.radius.value())),
            curvature: mix(p.curvature, q.curvature),
            second: if t < 0.5 { p.second } else { q.second },
        };
        Entry {
            shift: y,
            lift: Meters::new(mix(a.lift.value(), b.lift.value())),
            roll: Radians::new(mix(a.roll.value(), b.roll.value())),
            left: side(a.left, b.left),
            right: side(a.right, b.right),
        }
    }

    /// The rolling radius difference `r_L − r_R` at shift `y`.
    #[must_use]
    pub fn rolling_difference(&self, y: Meters) -> Meters {
        let e = self.at(y);
        e.left.radius - e.right.radius
    }

    /// The equivalent conicity for a kinematic oscillation of amplitude `amplitude`, by harmonic linearisation of the
    /// rolling radius difference (EN 15302:2021 §6; Wickens §2.6): `λ = (1/(2πŷ)) ∫₀^{2π} Δr(ŷ sin t) sin t dt`;
    /// `None` for an amplitude that is not positive.
    #[must_use]
    pub fn conicity(&self, amplitude: Meters) -> Option<f64> {
        let a = amplitude.value();
        if a.is_nan() || a <= 0.0 {
            return None;
        }
        // A periodic integrand: the plain sum over one period is the trapezoid rule.
        let mut sum = 0.0;
        let mut i = 0.0;
        while i < PERIOD {
            let t = 2.0 * PI * i / PERIOD;
            sum += self.rolling_difference(Meters::new(a * sin(t))).value() * sin(t);
            i += 1.0;
        }
        Some(sum / PERIOD / a)
    }
}
