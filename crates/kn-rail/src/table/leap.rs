//! Reading the table across the leap from tread to flange.
//!
//! Between two entries whose contacts are different places on a wheel, the rigid pose is not a straight line: the axle
//! stays on the tread until the flange's gap closes, then rides up the flange. Each place keeps its own rigid height
//! through the interval, the height the axle would stand at on that place alone, and is read by interpolation as a
//! smooth function of the shift; the wheel stands on whichever place is higher, and the other is its second at the
//! gap between them (the rigid-profile method of Wickens, *Fundamentals of Rail Vehicle Dynamics*, 2003, §2.3: the
//! contact is where the profiles come nearest). Interpolating the entries' lift and roll straight across instead
//! would put the axle above the tread before the flange touched, into the tread by the flange's rise over the
//! interval.

use kn_units::{Meters, Radians};

use super::side::APART;
use super::solve::{Contact, Entry, Seat, Second};

/// One place on a wheel: its contact, and the axle's rigid height on it alone, `lift + out roll − gap`.
#[derive(Clone, Copy)]
struct Place {
    at: Second,
    height: f64,
}

/// A wheel's places in a pose of `lift` and `roll`, the contact first, `side` +1 on the left and −1 on the right.
fn places((lift, roll): (f64, f64), c: &Contact, side: f64) -> [Option<Place>; 2] {
    let first =
        Second { gap: Meters::new(0.0), across: c.across, angle: c.angle, radius: c.radius, curvature: c.curvature };
    let height = |p: Second| lift + side * p.across.value() * roll - p.gap.value();
    [Some(first), c.second].map(|p| p.map(|at| Place { at, height: height(at) }))
}

fn same(p: &Place, q: &Place) -> bool {
    (p.at.across.value() - q.at.across.value()).abs() < APART
}

fn mix(p: &Place, q: &Place, t: f64) -> Place {
    let m = |a: f64, b: f64| a + (b - a) * t;
    Place {
        at: Second {
            gap: Meters::new(0.0),
            across: Meters::new(m(p.at.across.value(), q.at.across.value())),
            angle: Radians::new(m(p.at.angle.value(), q.at.angle.value())),
            radius: Meters::new(m(p.at.radius.value(), q.at.radius.value())),
            curvature: m(p.at.curvature, q.at.curvature),
        },
        height: m(p.height, q.height),
    }
}

/// A wheel's places matched from one entry to the next and read at `t`, the higher first: `None` where either entry's
/// contact has no match at the other end.
fn wheel(a: ((f64, f64), &Contact), b: ((f64, f64), &Contact), side: f64, t: f64) -> Option<(Place, Option<Place>)> {
    let ours = places(a.0, a.1, side);
    let theirs = places(b.0, b.1, side);
    let matched = |p: &Place| theirs.iter().flatten().find(|q| same(p, q)).copied();
    let [first, second] = ours;
    let first = first?;
    let one = mix(&first, &matched(&first)?, t);
    let other = match second {
        Some(s) => matched(&s).map(|q| mix(&s, &q, t)),
        None => None,
    };
    // The other end's contact must be one of these places, or it comes from nowhere.
    let [their_first, _] = theirs;
    let their_first = their_first?;
    if !same(&first, &their_first) && !second.is_some_and(|s| same(&s, &their_first)) {
        return None;
    }
    Some(match other {
        Some(o) if o.height > one.height => (o, Some(one)),
        _ => (one, other),
    })
}

/// The entry at shift `y` between `a` and `b` at `t`, each wheel on its higher place: `None` where a wheel's places do
/// not match from one entry to the other, or the two wheels stand at one place across.
pub(super) fn across(y: Meters, a: &Entry, b: &Entry, t: f64) -> Option<Entry> {
    let pose = |e: &Entry| (e.lift.value(), e.roll.value());
    let (left, left_other) = wheel((pose(a), &a.left), (pose(b), &b.left), 1.0, t)?;
    let (right, right_other) = wheel((pose(a), &a.right), (pose(b), &b.right), -1.0, t)?;
    let (out_left, out_right) = (left.at.across.value(), -right.at.across.value());
    let span = out_left - out_right;
    if span.abs() < APART {
        return None;
    }
    let roll = (left.height - right.height) / span;
    let lift = left.height - out_left * roll;
    let contact = |p: Place, other: Option<Place>, side: f64| Contact {
        across: p.at.across,
        angle: p.at.angle,
        radius: p.at.radius,
        curvature: p.at.curvature,
        second: other.map(|o| Second {
            gap: Meters::new((lift + side * o.at.across.value() * roll - o.height).max(0.0)),
            ..o.at
        }),
    };
    Some(Entry {
        shift: y,
        lift: Meters::new(lift),
        roll: Radians::new(roll),
        left: contact(left, left_other, 1.0),
        right: contact(right, right_other, -1.0),
    })
}

/// One wheel alone at `offset` between seats `a` and `b` at `t`, on its higher place: `None` where its places do not
/// match from one seat to the other.
pub(super) fn seat(offset: Meters, a: &Seat, b: &Seat, t: f64) -> Option<Seat> {
    let pose = |s: &Seat| (s.lift.value(), 0.0);
    let (on, other) = wheel((pose(a), &a.contact), (pose(b), &b.contact), 1.0, t)?;
    Some(Seat {
        offset,
        lift: Meters::new(on.height),
        contact: Contact {
            across: on.at.across,
            angle: on.at.angle,
            radius: on.at.radius,
            curvature: on.at.curvature,
            second: other.map(|o| Second { gap: Meters::new((on.height - o.height).max(0.0)), ..o.at }),
        },
    })
}
