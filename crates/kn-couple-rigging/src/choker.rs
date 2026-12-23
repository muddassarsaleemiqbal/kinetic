//! The choker hitch (`docs/catalogue/lifting.md`, `sling`; PLAN's "slings into slings"; §835's "Left out"): a sling
//! passed round the load and back through its own eye, so that the lift's own pull is what grips it.
//!
//! Two things come of choking a sling. It is worth less: the bend where it chokes itself cuts into its strength, and
//! the riggers' tables hold a choked sling to 75 % of what it lifts hanging straight (wire rope; 80 % for web and
//! chain, which bend more kindly). And that 75 % is for a choke that stands at 120° or wider: draw the legs in and
//! the eye squeezes the load harder and the sling harder still, so the tables fall away to 87 % of the choker rating
//! at 90°, 74 % at 60° and 62 % at 30° (ASME B30.9, the choke angle's table).
//!
//! What stops the load sliding through the choke is friction, and that is the capstan's own `e^(μ β)`: the sling
//! wraps the load by `β`, and the slack side holds that many times less than the hauling side. A round load choked
//! once round holds while the two ends of the sling are within that ratio, and slides through as soon as its weight
//! leans further to one side than the wrap can take. So a pipe slung off its middle swings level if the choke holds,
//! and runs out of the sling if it does not.

use kn_math::det;
use kn_units::{Meters, Newtons, Radians};

/// What a choked sling keeps of its straight rating, by what it is made of: wire rope, and web or chain.
const CHOKED: (f64, f64) = (0.75, 0.80);
/// The share of that again at a choke angle of 120° and under (ASME B30.9's own table).
const ANGLES: [(f64, f64); 5] = [(0.0, 0.50), (30.0, 0.62), (60.0, 0.74), (90.0, 0.87), (120.0, 1.00)];
/// Steel on steel, dry, and on a web sling: what the wrap holds by.
const RUBS: (f64, f64) = (0.16, 0.30);

/// What the sling is made of.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Sling {
    /// Wire rope.
    #[default]
    Wire,
    /// Polyester web, or chain, which keep a little more in a choke.
    Web,
}

impl Sling {
    /// The share of its straight rating it keeps choked at 120° or wider.
    #[must_use]
    pub const fn choked(self) -> f64 {
        match self {
            Self::Wire => CHOKED.0,
            Self::Web => CHOKED.1,
        }
    }

    /// What it grips the load with.
    #[must_use]
    pub const fn rubs(self) -> f64 {
        match self {
            Self::Wire => RUBS.0,
            Self::Web => RUBS.1,
        }
    }
}

/// The share of its straight rating a `sling` keeps choked with its legs `angle` apart.
#[must_use]
pub fn rating(sling: Sling, angle: Radians) -> f64 {
    let degrees = angle.value().abs().to_degrees().min(180.0);
    let band = ANGLES.windows(2).find_map(|w| match w {
        [(a, x), (b, y)] if degrees <= *b => Some(x + (y - x) * (degrees - a).max(0.0) / (b - a)),
        _ => None,
    });
    sling.choked() * band.unwrap_or(1.0)
}

/// How many times more the hauling side of a choke may pull than its slack side before the sling slides round the
/// load: the capstan's `e^(μ β)` for a `sling` wrapped `wrap`.
#[must_use]
pub fn holds(sling: Sling, wrap: Radians) -> f64 {
    det::exp(sling.rubs() * wrap.value().abs())
}

/// Whether a load of weight `weight` hung in a choke `wrap` round it slides through, with its centre of gravity
/// `off` m from under the choke and the load `half` m from the choke to its far end: the choke carries the weight,
/// and the load's own lean puts `weight × off / half` more on one side of it than the other.
#[must_use]
pub fn slides(sling: Sling, wrap: Radians, weight: Newtons, (off, half): (Meters, Meters)) -> bool {
    let lean = weight.value().abs() * (off.value().abs() / half.value().max(1e-6)).min(1.0);
    let evenly = 0.5 * weight.value().abs();
    let (high, low) = (evenly + 0.5 * lean, (evenly - 0.5 * lean).max(1e-9));
    high / low > holds(sling, wrap)
}

#[cfg(test)]
mod tests;
