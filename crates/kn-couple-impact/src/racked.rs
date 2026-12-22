//! A window's frame wrenched by the parts it is built of: its four corners, each on its own body (a cab's posts and
//! header, a door's shell), say how far it leans out of square and winds out of its plane, and its pane breaks by it
//! ([`Glazing::rack`]).

use kn_impact::{Glazing, Rebate};
use kn_math::DVec3;
use kn_physics::{BodyId, World};
use kn_units::Meters;

/// A frame's corners, in order round it, each on a body in its own axes, and its rebate.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Racked {
    /// The corners: the first two are the sill's ends.
    pub corners: [(BodyId, DVec3); 4],
    /// The pane's rebate.
    pub rebate: Rebate,
}

impl Racked {
    /// The frame whose corners are at the world points `at` now, each on its body; `None` for a body not in `world`.
    #[must_use]
    pub fn on(world: &World, at: [(BodyId, DVec3); 4], rebate: Rebate) -> Option<Self> {
        let mut corners = at;
        for (body, point) in &mut corners {
            let pose = world.pose(*body)?;
            *point = pose.rotation.conjugate() * (*point - pose.position);
        }
        Some(Self { corners, rebate })
    }

    /// How far out of square it leans, rad, and how far its third corner stands off the plane of the others. A
    /// parallelogram's diagonals differ by its lean: `p² − q² = 4 b h sin γ`.
    #[must_use]
    pub fn lean(&self, world: &World) -> Option<(f64, Meters)> {
        let mut at = [DVec3::ZERO; 4];
        for (to, (body, point)) in at.iter_mut().zip(&self.corners) {
            let pose = world.pose(*body)?;
            *to = pose.position + pose.rotation * *point;
        }
        let [a, b, c, d] = at;
        let (sill, side) = (b - a, d - a);
        let across = sill.length() * side.length();
        if across <= 0.0 {
            return None;
        }
        let sine = ((c - a).length_squared() - (d - b).length_squared()) / (4.0 * across);
        let off = (c - a).dot(sill.cross(side).normalize_or_zero());
        Some((libm::asin(sine.clamp(-1.0, 1.0)), Meters::new(off)))
    }

    /// Racks `pane`, the one it holds, as `world` has it now.
    pub fn rack(&self, world: &World, pane: &mut Glazing) {
        if let Some((shear, warp)) = self.lean(world) {
            pane.rack(&self.rebate, shear, warp);
        }
    }
}

#[cfg(test)]
mod tests;
