//! The chain as a catenary.

use kn_math::{DVec3, det};
use kn_units::{Meters, Newtons, Radians};

use super::Mooring;

/// How a chain hangs.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Hangs {
    /// The pull along the water, the same all the way down.
    pub along: Newtons,
    /// What it pulls down with at the bow.
    pub down: Newtons,
    /// How much of it lies on the bed.
    pub lies: Meters,
    /// Its angle over the bed at the anchor.
    pub lifts: Radians,
}

/// The chain of `weighs` N/m and stiffness `stretches` N, `length` m of it out, whose ends stand `across` m apart and `up` m over each other.
#[must_use]
pub fn hangs(chain: (f64, f64), length: f64, across: f64, up: f64) -> Hangs {
    eased(chain, &|_| 0.0, length, across, up)
}

/// [`hangs`] with something in the line that gives by `gives(T)` m under a pull of `T` N, weighing no more than the chain does.
#[must_use]
pub(super) fn eased(
    (weighs, stretches): (f64, f64),
    gives: &impl Fn(f64) -> f64,
    length: f64,
    across: f64,
    up: f64,
) -> Hangs {
    let up = up.max(0.01);
    if across <= length - up {
        // Straight down, the rest of it in a heap.
        return Hangs {
            along: Newtons::new(0.0),
            down: Newtons::new(weighs * up.min(length)),
            lies: Meters::new((length - up).max(0.0)),
            lifts: Radians::new(0.0),
        };
    }
    // Drawn taut it pulls along the straight line between its ends.
    let across = across.max(1e-3);
    let steep = up / across;
    let leans = det::sqrt(1.0 + steep * steep);
    let drawn = |along: f64| length * (1.0 + (along * leans + 0.5 * weighs * up) / stretches) + gives(along * leans);
    // What it spans at `along`, and how much of it is off the bed.
    let spans = |along: f64| {
        let (a, whole) = (along / weighs, drawn(along));
        let off = det::sqrt(up * (up + 2.0 * a));
        if off <= whole {
            (whole - off + a * acosh(1.0 + up / a), off)
        } else {
            let chord = det::sqrt((whole * whole - up * up).max(0.0));
            (2.0 * a * asinh(chord / (2.0 * a)), whole)
        }
    };
    let (mut low, mut high) = (1e-6 * weighs * up, stretches);
    for _ in 0..44 {
        let middle = det::sqrt(low * high);
        if spans(middle).0 < across {
            low = middle;
        } else {
            high = middle;
        }
    }
    let along = det::sqrt(low * high);
    let (whole, off) = (drawn(along), spans(along).1);
    let (down, lifts) = if off < whole {
        (weighs * off, 0.0)
    } else {
        let half = across * weighs / (2.0 * along);
        let down = 0.5 * weighs * (whole + up / det::tanh(half));
        (down, det::atan2((down - weighs * whole).max(0.0), along))
    };
    Hangs {
        along: Newtons::new(along),
        down: Newtons::new(down),
        lies: Meters::new((whole - off).max(0.0)),
        lifts: Radians::new(lifts),
    }
}

impl Hangs {
    /// The point of `mooring`'s chain a share `share` of the way over the water from its anchor to the bow, m.
    #[must_use]
    pub fn along_it(&self, mooring: &Mooring, bow: DVec3, share: f64) -> DVec3 {
        let from = mooring.anchor;
        let whole = det::hypot(bow.x - from.x, bow.z - from.z);
        let level = DVec3::new(share * (bow.x - from.x), 0.0, share * (bow.z - from.z));
        let up = bow.y - from.y;
        let a = self.along.value() / mooring.tackle.weighs();
        let risen = if self.lies.value() > 0.0 && a > 0.0 {
            // From where it leaves the bed: `a (cosh(x / a) − 1)`.
            let x = (share * whole - self.lies.value()).max(0.0) / a;
            (0.5 * a * (det::exp(x) + det::exp(-x) - 2.0)).min(up)
        } else {
            share * up
        };
        from + level + DVec3::Y * risen
    }
}

fn asinh(x: f64) -> f64 {
    det::ln(x + det::sqrt(x * x + 1.0))
}

fn acosh(x: f64) -> f64 {
    det::ln(x + det::sqrt((x * x - 1.0).max(0.0)))
}
