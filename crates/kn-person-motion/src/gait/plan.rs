//! The next footfall over the ground, and the step-height envelope (`person-body-balance.md` PER-05;
//! `person-motion-interaction.md` §2.1 and §3.2).
//!
//! The ground is scanned along the new foot's line, from the stance ankle out past the planned step. Where it is
//! smooth (a floor or a slope) the foot lands a step's length ahead. Where it jumps (a stair's riser, a truck's
//! step, a block's face, a kerb going down) the foot lands on the first level past the jump, the whole sole on it:
//! one tread a step on a stair, never a sole across an edge. The level's rise over the stance's ground is then held
//! to the envelope: up to 400 mm is walked (ISO 2867's highest access step, `docs/catalogue/structure.md`'s `step`),
//! higher is a mantle up to 1.15 m (§3.2a) and refused beyond; down more than 400 mm is a drop, not a step.

use kn_math::{DVec3, det};
use kn_units::Meters;

use super::swing::HIGH_FACE;

/// The ground's height at a point of the ground plane, world.
pub trait Ground {
    /// The height at `(x, z)`.
    fn height(&self, x: f64, z: f64) -> f64;

    /// How the ground at `(x, z)` looks to hold a boot, as a friction coefficient; none where it looks like any dry ground, or
    /// where nobody can tell.
    fn grip(&self, _x: f64, _z: f64) -> Option<f64> {
        None
    }
}

impl<F: Fn(f64, f64) -> f64> Ground for F {
    fn height(&self, x: f64, z: f64) -> f64 {
        self(x, z)
    }
}

/// The boot's sole about its ankle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sole {
    /// The heel behind the ankle.
    pub heel: Meters,
    /// The toe ahead of the ankle.
    pub toe: Meters,
    /// The ankle's height over the sole.
    pub ankle: Meters,
}

/// The highest rises walked and mantled.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Envelope {
    /// The highest step walked up, and the deepest walked down.
    pub walk: Meters,
    /// The highest ledge mantled.
    pub mantle: Meters,
}

impl Envelope {
    /// 400 mm walked (ISO 2867; `structure.md`'s `step`), 1.15 m mantled (`person-motion-interaction.md` §3.2a).
    pub const PERSON: Self = Self { walk: Meters::new(0.400), mantle: Meters::new(1.15) };
}

/// Where a foot lands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Footfall {
    /// The ankle's place on the ground plane, its height the ground's under the sole.
    pub at: DVec3,
    /// The level's rise over the stance foot's ground (negative down).
    pub rise: Meters,
}

/// What the next step is.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Step {
    /// A walking step.
    Walk(Footfall),
    /// A ledge over the walking envelope but within the mantle's: walking refuses it; a mantle may climb it.
    Mantle(Footfall),
    /// A drop deeper than a step: walking refuses it.
    Drop(Footfall),
    /// A face higher than a mantle reaches.
    Refused(Footfall),
}

/// The scan's spacing along the line, m.
const SPACING: f64 = 0.01;
/// The rise over one spacing that counts as a jump rather than a slope, m: steeper than about 63° (estimate,
/// `docs/decisions.md` §415).
const JUMP: f64 = 0.02;
/// How far in from a level's edges the sole is kept, m (estimate, §415).
const FIT: f64 = 0.01;
/// How far the scan looks past a jump for the level's far edge, m.
const LOOK: f64 = 2.0;
/// The least drop walked up to before it is stepped down, and the least way to its edge that takes a step, m
/// (estimates, `docs/decisions.md` §801).
const EDGE: f64 = 0.03;
const TO_THE_EDGE: f64 = 0.08;

/// The next footfall for a foot leaving from beside the stance foot: the stance ankle `from` (its height the ground
/// under its sole), the new foot's line `aside` of it across the heading, a step of `length` along `heading` (a
/// horizontal unit vector), over `ground`, with `sole` and `envelope`.
#[must_use]
pub fn next(
    from: DVec3,
    aside: DVec3,
    heading: DVec3,
    length: Meters,
    sole: &Sole,
    envelope: &Envelope,
    ground: &impl Ground,
) -> Step {
    let line = DVec3::new(from.x + aside.x, 0.0, from.z + aside.z);
    let at = |x: f64| {
        let p = line + heading * x;
        ground.height(p.x, p.z)
    };
    let (heel, toe) = (sole.heel.value(), sole.toe.value());
    let samples = |from: f64, to: f64| {
        let n = pieces((to - from) / SPACING);
        (0..=n).map(move |k| from + (to - from) * f64::from(k) / f64::from(n))
    };
    // The first jump past the stance ankle, out to the step's toe.
    let end = length.value() + toe;
    let jump = |from: f64, to: f64| {
        let mut last = at(from);
        samples(from, to).skip(1).find(|x| {
            let h = at(*x);
            let j = (h - last).abs() > JUMP;
            last = h;
            j
        })
    };
    let x = match jump(0.0, end) {
        None => length.value(),
        Some(e1) => {
            let e2 = jump(e1 + SPACING, e1 + LOOK).unwrap_or(e1 + LOOK);
            let first = e1 + heel + FIT;
            let last = e2 - SPACING - toe - FIT;
            let level = at(e1);
            let brink = e1 - SPACING - toe - FIT;
            if at(e1 - SPACING) - level > EDGE && brink > TO_THE_EDGE {
                // Down a step whose edge is farther off than the toe: up to the edge first (§801).
                brink
            } else if last >= first {
                let rise = level - at(e1 - SPACING);
                // Up a stair's riser the foot goes no farther than its heel over the nose, onto a landing as onto a
                // tread: a stride past it would leave the body a whole step behind and a riser under its foot.
                if rise > 0.0 && rise <= HIGH_FACE { first } else { det::clamp(length.value(), first, last) }
            } else if at(e1 - SPACING) < level && at(e2) >= level {
                // A tread shorter than the sole going up: the toe against the next riser, the heel over the lower
                // ground behind, the ankle still over the tread.
                det::max(last, e1 + FIT)
            } else {
                // Going down, or a short ledge: the heel in from the edge, the toe over the lower ground ahead.
                first
            }
        }
    };
    let support = samples(x - heel, x + toe).map(at).fold(f64::NEG_INFINITY, f64::max);
    let rise = support - from.y;
    let fall = Footfall { at: DVec3::new(line.x, support, line.z) + heading * x, rise: Meters::new(rise) };
    let walk = envelope.walk.value() + 1e-9;
    if rise > envelope.mantle.value() + 1e-9 {
        Step::Refused(fall)
    } else if rise > walk {
        Step::Mantle(fall)
    } else if rise < -walk {
        Step::Drop(fall)
    } else {
        Step::Walk(fall)
    }
}

/// The ground's heights under a sole whose ankle stands at `at` facing `heading`, heel to toe at the scan's
/// spacing: the highest and the lowest.
#[must_use]
pub fn under(at: DVec3, heading: DVec3, sole: &Sole, ground: &impl Ground) -> (f64, f64) {
    let (heel, toe) = (sole.heel.value(), sole.toe.value());
    let n = pieces((heel + toe) / SPACING);
    (0..=n)
        .map(|k| {
            let p = at + heading * (-heel + (heel + toe) * f64::from(k) / f64::from(n));
            ground.height(p.x, p.z)
        })
        .fold((f64::NEG_INFINITY, f64::INFINITY), |(hi, lo), h| (det::max(hi, h), det::min(lo, h)))
}

/// The whole number of pieces, at least one and at most 2¹⁶, that cut a span `x` units long into pieces of at most
/// one unit, by bisection on its bits (no float-to-integer cast).
fn pieces(x: f64) -> u32 {
    let x = det::clamp(x, 1.0, 65_536.0);
    let mut out = 0_u32;
    for bit in (0..17).rev() {
        let w = 1_u32 << bit;
        if f64::from(out | w) <= x {
            out |= w;
        }
    }
    if f64::from(out) < x { out.saturating_add(1) } else { out }
}
