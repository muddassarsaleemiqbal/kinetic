//! Thin plates that ripple (`damage-wear-structure.md` §3.2 item 3): a wide thin wall pressed along its length buckles
//! between its edges long before the steel yields, and the load moves to the strips beside the edges, which carry on.
//!
//! **How much is left** (EN 1993-1-5 §4.4, Winter's formula): with the plate's slenderness
//! `λ̄_p = (c / t) / (28.4 ε √k_σ)`, `ε = √(235 MPa / f_y)`, a wall held at both edges and pressed evenly (`k_σ = 4`)
//! keeps `ρ = (λ̄_p − 0.22) / λ̄_p²` of its width past 0.673, and a flange's free half (`k_σ = 0.43`)
//! `ρ = (λ̄_p − 0.188) / λ̄_p²` past 0.748; a stockier one keeps it whole.

use kn_math::det;
use kn_units::{Meters, Pascals, SquareMeters};

use crate::profile::{Profile, Properties};

/// How a flat part of a section is held.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Held {
    /// Along both its edges: a box's wall, an I's web.
    BothEdges,
    /// Along one: a flange's half.
    OneEdge,
}

/// The share of a flat part's width that still carries load when `width` of it, `thick` through and held as `held`, is
/// pressed to `yield_strength`.
#[must_use]
pub fn effective_width(width: Meters, thick: Meters, held: Held, yield_strength: Pascals) -> f64 {
    let (c, t, fy) = (width.value(), thick.value(), yield_strength.value());
    if c <= 0.0 || t <= 0.0 || fy <= 0.0 {
        return 1.0;
    }
    let (k, from, less) = match held {
        Held::BothEdges => (4.0, 0.673, 0.22),
        Held::OneEdge => (0.43, 0.748, 0.188),
    };
    let slender = c / t / (28.4 * det::sqrt(235e6 / fy) * det::sqrt(k));
    if slender <= from { 1.0 } else { det::min((slender - less) / (slender * slender), 1.0) }
}

impl Profile {
    /// Its properties as a column pressed evenly to `yield_strength` finds them: its area less what its thin walls lose by
    /// rippling, its second moments its own, as EN 1993-1-1 §6.3.1 wants them for a [`super::Column`]. A round tube's wall is taken as whole (EN 1993-1-1 table 5.2 keeps it so to `d / t = 90 ε²`).
    #[must_use]
    pub fn pressed(&self, yield_strength: Pascals) -> Properties {
        let whole = self.properties();
        let lost = |c: f64, t: f64, held| {
            c.max(0.0) * t * (1.0 - effective_width(Meters::new(c), Meters::new(t), held, yield_strength))
        };
        let less = match *self {
            Self::I { depth, width, web, flange, root } => {
                let half = 0.5 * (width.value() - web.value()) - root.value();
                let clear = depth.value() - 2.0 * (flange.value() + root.value());
                4.0 * lost(half, flange.value(), Held::OneEdge) + lost(clear, web.value(), Held::BothEdges)
            }
            Self::Box { height, width, wall, corner } => {
                let t = wall.value();
                let flat = |side: f64| lost(side - 2.0 * corner.value().max(t), t, Held::BothEdges);
                2.0 * (flat(height.value()) + flat(width.value()))
            }
            Self::Tube { .. } => 0.0,
        };
        Properties { area: SquareMeters::new((whole.area.value() - less).max(0.0)), ..whole }
    }
}
