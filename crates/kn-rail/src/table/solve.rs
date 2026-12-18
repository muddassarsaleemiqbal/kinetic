//! Solving one lateral shift: the lift and roll at which both wheels touch.

use kn_units::{Meters, Radians};

use super::side::{Near, Rail, Wheel, least, nearest};
use crate::section::Section;

/// Bisection steps on the roll: 2⁻⁵⁰ of the range.
const STEPS: u32 = 50;
/// The widest roll searched, either way.
const ROLL: f64 = 0.05;

/// A wheel profile and a rail profile, and how they sit in the track.
#[derive(Clone, Debug, PartialEq)]
pub struct Pair {
    /// The wheel's section, `(u, r)` from its taping line.
    pub wheel: Section,
    /// The rail's section, `(v, h)` from its head's centre line.
    pub rail: Section,
    /// The half distance between the wheels' taping lines, `s₀`.
    pub taping: Meters,
    /// The half distance between the rails' head centre lines.
    pub rail_at: Meters,
    /// The rail's inclination towards the track's centre (1:40 is `atan(1/40)`).
    pub incline: Radians,
}

/// One wheel's contact.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Contact {
    /// Its distance out from the track's centre.
    pub across: Meters,
    /// The contact angle: the slope of the common tangent, rising outwards (the flange's face is steep and positive).
    pub angle: Radians,
    /// The wheel's rolling radius there.
    pub radius: Meters,
    /// The relative curvature across the rail there, in 1/m: the wheel's and the rail's together, for Hertz.
    pub curvature: f64,
    /// The next separate place of near contact, if any: the flange beside the tread, or the tread beside the flange.
    pub second: Option<Second>,
}

/// A wheel's second place of near contact: where it is, and how far it stands clear of its rail.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Second {
    /// Its vertical gap over the rail with the wheelset where the first contact puts it.
    pub gap: Meters,
    /// Its distance out from the track's centre.
    pub across: Meters,
    /// Its contact angle.
    pub angle: Radians,
    /// The wheel's rolling radius there.
    pub radius: Meters,
    /// The relative curvature across the rail there, in 1/m.
    pub curvature: f64,
}

/// The wheelset at one lateral shift.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Entry {
    /// The shift towards the left rail.
    pub shift: Meters,
    /// The axle's height over the rails' common datum.
    pub lift: Meters,
    /// The roll, positive raising the left wheel.
    pub roll: Radians,
    /// The left wheel's contact.
    pub left: Contact,
    /// The right wheel's contact.
    pub right: Contact,
}

/// One wheel over its rail alone, unrolled: the rigid pose the wheelset's rows read each wheel's places from, the
/// wheel's own offset carrying the swing of its underside when the wheelset rolls.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Seat {
    /// The wheel's offset outward from its place centred on the track.
    pub offset: Meters,
    /// The axle's height over the rails' datum at which the wheel just touches.
    pub lift: Meters,
    /// Where it touches, and its second place.
    pub contact: Contact,
}

/// Both sides of a pair, ready to solve.
pub(super) struct Sides {
    rail: Rail,
    wheel: Wheel,
}

impl Sides {
    pub(super) fn new(pair: &Pair) -> Self {
        Sides {
            rail: Rail::new(&pair.rail, pair.rail_at.value(), pair.incline.value()),
            wheel: Wheel::new(&pair.wheel, pair.taping.value()),
        }
    }

    /// One wheel alone at `offset` outward and no roll: the axle's height at which it just touches, and where.
    pub(super) fn alone(&self, offset: f64) -> Seat {
        let lift = self.lift(offset, 0.0);
        Seat {
            offset: Meters::new(offset),
            lift: Meters::new(lift),
            contact: contact(nearest(&self.rail, &self.wheel, (offset, lift, 0.0))),
        }
    }

    /// The left wheel's lift at which it just touches, with its shift and roll.
    fn lift(&self, shift: f64, roll: f64) -> f64 {
        -least(&self.rail, &self.wheel, (shift, 0.0, roll))
    }

    /// The right wheel's gap when the left touches: each side sees the shift and roll mirrored.
    fn right_gap(&self, shift: f64, roll: f64) -> f64 {
        least(&self.rail, &self.wheel, (-shift, self.lift(shift, roll), -roll))
    }

    /// The entry at `shift`, `None` where either wheel is off its rail or the roll leaves the search.
    pub(super) fn solve(&self, shift: f64) -> Option<Entry> {
        // Rolling up raises the left wheel's points and so lowers the axle; the right wheel's gap falls with roll.
        let (mut lo, mut hi) = (-ROLL, ROLL);
        let (g_lo, g_hi) = (self.right_gap(shift, lo), self.right_gap(shift, hi));
        if !g_lo.is_finite() || !g_hi.is_finite() || g_lo < 0.0 || g_hi > 0.0 {
            return None;
        }
        for _ in 0..STEPS {
            let mid = 0.5 * (lo + hi);
            if self.right_gap(shift, mid) > 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let roll = 0.5 * (lo + hi);
        let lift = self.lift(shift, roll);
        let left = contact(nearest(&self.rail, &self.wheel, (shift, lift, roll)));
        let right = contact(nearest(&self.rail, &self.wheel, (-shift, lift, -roll)));
        Some(Entry { shift: Meters::new(shift), lift: Meters::new(lift), roll: Radians::new(roll), left, right })
    }
}

fn contact((first, second): (Near, Option<Near>)) -> Contact {
    Contact {
        across: Meters::new(first.x),
        angle: Radians::new(first.angle),
        radius: Meters::new(first.radius),
        curvature: first.curvature,
        second: second.map(|n| Second {
            gap: Meters::new(n.gap),
            across: Meters::new(n.x),
            angle: Radians::new(n.angle),
            radius: Meters::new(n.radius),
            curvature: n.curvature,
        }),
    }
}
