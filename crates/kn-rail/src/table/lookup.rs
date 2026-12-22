//! The table built once, and read by interpolation.

use core::f64::consts::PI;

use kn_units::{Meters, Radians};
use libm::sin;

use super::leap;
use super::side::{APART, usize_of};
use super::solve::{Contact, Entry, Pair, Seat, Second, Sides};
use super::zones::Zones;

/// The widest shift tabulated, either way.
const WIDEST: f64 = 0.015;
/// Intervals across the table: 128 entries less one.
const INTERVALS: f64 = 127.0;
/// The widest offset either way one wheel alone is tabulated at: the shift and the swing of its underside as the
/// wheelset rolls.
const SEATS: f64 = 0.03;
/// Intervals across one wheel's seats: a tenth of a millimetre each.
const SEAT_INTERVALS: f64 = 600.0;
/// Trapezoid points over one period for the conicity.
const PERIOD: f64 = 256.0;

/// The contact geometry of a pair of profiles against the wheelset's shift.
#[derive(Clone, Debug, PartialEq)]
pub struct ContactTable {
    entries: Vec<Entry>,
    /// One wheel alone at each offset: its tread's place and its flange's.
    seats: Vec<Zones>,
    /// Where one wheel's flange tops its rail, where it has a flange.
    crest: Option<Meters>,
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
        let mut seats = Vec::new();
        let mut i = 0.0;
        while i <= SEAT_INTERVALS {
            seats.push(sides.alone(-SEATS + 2.0 * SEATS * i / SEAT_INTERVALS));
            i += 1.0;
        }
        let crest = crest(&seats);
        Some(ContactTable { entries, seats, crest })
    }

    /// The offset outward at which a wheel's flange stands on its rail's crown, its highest: past it the wheel comes
    /// down the rail's far side (`rail.md` §4.1's `y_crown`). The widest offset tabulated, 30 mm, where its tip is
    /// still rising over the crown there. `None` for a wheel with no flange, which never climbs.
    #[must_use]
    pub const fn crest(&self) -> Option<Meters> {
        self.crest
    }

    /// One wheel alone, unrolled, at `offset` outward from its place centred on the track: the axle's height at which
    /// it just touches, and its places, its tread's and its flange's, each smooth in the offset (`zones`); held at the
    /// ends.
    #[must_use]
    pub fn seat(&self, offset: Meters) -> Seat {
        let f = (offset.value().clamp(-SEATS, SEATS) + SEATS) / (2.0 * SEATS) * SEAT_INTERVALS;
        let base = f.floor().clamp(0.0, SEAT_INTERVALS - 1.0);
        let index = usize_of(base).unwrap_or(0);
        let a = self.seats.get(index).copied().unwrap_or_default();
        let b = self.seats.get(index + 1).copied().unwrap_or(a);
        let t = (f - base).clamp(0.0, 1.0);
        a.mix(&b, t).seat(offset)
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

    /// The geometry at shift `y`, held at the table's ends, each contact mixed with its neighbour's where they are one
    /// place on the wheel; across the leap from one place to another each place's rigid height is read on its own and
    /// the wheel stands on the higher (`leap`), the nearer entry's kept whole only where the places do not match.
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
        let near = t < 0.5;
        let leaps = |p: &Contact, q: &Contact| (p.across.value() - q.across.value()).abs() >= APART;
        if (leaps(&a.left, &b.left) || leaps(&a.right, &b.right))
            && let Some(entry) = leap::across(y, &a, &b, t)
        {
            return entry;
        }
        // A contact is mixed with its neighbour's only where both are the same place on the wheel: across the leap from
        // tread to flange the nearer entry's is kept whole, and the other place is its second.
        let same = |p: f64, q: f64| (p - q).abs() < APART;
        let second = |p: Option<Second>, q: Option<Second>| match (p, q) {
            (Some(p), Some(q)) if same(p.across.value(), q.across.value()) => Some(Second {
                gap: Meters::new(mix(p.gap.value(), q.gap.value())),
                across: Meters::new(mix(p.across.value(), q.across.value())),
                angle: Radians::new(mix(p.angle.value(), q.angle.value())),
                radius: Meters::new(mix(p.radius.value(), q.radius.value())),
                curvature: mix(p.curvature, q.curvature),
            }),
            _ => {
                if near {
                    p
                } else {
                    q
                }
            }
        };
        let side = |p: Contact, q: Contact| {
            if !same(p.across.value(), q.across.value()) {
                return if near { p } else { q };
            }
            Contact {
                across: Meters::new(mix(p.across.value(), q.across.value())),
                angle: Radians::new(mix(p.angle.value(), q.angle.value())),
                radius: Meters::new(mix(p.radius.value(), q.radius.value())),
                curvature: mix(p.curvature, q.curvature),
                second: second(p.second, q.second),
            }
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

/// Outward from its centred place, the first offset at which the wheel stands as high as it ever does; `None` where it
/// never rises steeper than one in one, a tread with no flange.
fn crest(zones: &[Zones]) -> Option<Meters> {
    let mut i = -1.0;
    let seat = |z: &Zones| {
        i += 1.0;
        z.seat(Meters::new(-SEATS + 2.0 * SEATS * i / SEAT_INTERVALS))
    };
    let seats: Vec<Seat> = zones.iter().map(seat).collect();
    let outward = || seats.iter().filter(|s| s.offset.value() > 0.0);
    let steep = outward()
        .zip(outward().skip(1))
        .any(|(a, b)| b.lift.value() - a.lift.value() > b.offset.value() - a.offset.value());
    let top = outward().map(|s| s.lift.value()).fold(f64::NEG_INFINITY, f64::max);
    outward().find(|s| steep && s.lift.value() >= top).map(|s| s.offset)
}
