//! A blunt lip or tooth: the ground its rounded tip bears on, over and above the wedge its face shears
//! (`terrain.md` §4.1, `damage-wear-wear-faults.md` §2.8).
//!
//! The planar wedge is a knife's: it has no thickness at its tip. A tooth worn to a radius `r` meets the bank with a
//! quarter of a circle, and the soil under and ahead of it cannot climb the face: it fails as it does under a footing,
//! at Terzaghi's bearing capacity `q` for a strip as wide as the radius at the tip's depth
//! ([`kn_terrain_soil::capacity`]). With `q` normal to the quarter circle all along it and the soil's friction on the
//! steel, `tan δ`, dragging the tip back and down as the soil slides from its front to its underside,
//!
//! ```text
//! H_tip = q r w (1 + tan δ),     V_tip = −q r w (1 − tan δ)
//! ```
//!
//! the two projections of a quarter circle being its radius: a blunt tool pulls harder and will not stay down.

use kn_terrain_soil::{Footing, capacity};
use kn_units::{Meters, Newtons};

use super::{Cut, Tool};

/// What `tool`'s tip carries at the radius `radius`, over `across` of its width (its teeth's, or the whole lip's):
/// `[H, V]`, the draft, and the vertical force, positive down. Zero for a tip out of the ground.
#[must_use]
pub fn tip(tool: &Tool, radius: Meters, across: Meters) -> [Newtons; 2] {
    let (r, w, d) = (radius.value(), across.value(), tool.depth.value());
    if !(r > 0.0 && w > 0.0 && d > 0.0) {
        return [Newtons::new(0.0); 2];
    }
    // What lies on the surface ahead weighs on the failure as so much more depth.
    let deep = if tool.unit_weight.value() > 0.0 { d + tool.surcharge.value() / tool.unit_weight.value() } else { d };
    let strip = Footing::new(radius, across);
    let q = capacity(&strip, Meters::new(deep), tool.cohesion, tool.friction, tool.unit_weight).value();
    let (force, drag) = (q * r * w, libm::tan(tool.tool_friction.value()));
    [Newtons::new(force * (1.0 + drag)), Newtons::new(-force * (1.0 - drag))]
}

impl Cut {
    /// This cut with a tip of radius `radius` over `across` of the tool's width bearing on the ground too ([`tip`]).
    #[must_use]
    pub fn with_tip(self, tool: &Tool, radius: Meters, across: Meters) -> Self {
        let [draft, vertical] = tip(tool, radius, across);
        Self {
            draft: Newtons::new(self.draft.value() + draft.value()),
            vertical: Newtons::new(self.vertical.value() + vertical.value()),
            ..self
        }
    }
}
