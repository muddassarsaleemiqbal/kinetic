//! A body's added inertia (`docs/design/consistency.md` §2, `set_added_inertia`): the inertia of the fluid a body has
//! to move with it, a hull's in water or a wing's in air. It is a general symmetric 6 × 6, so a hull is heavier to
//! push sideways than ahead and its sway and yaw are coupled (Newman, *Marine Hydrodynamics*, MIT Press 1977, section
//! 4.13; Fossen, *Handbook of Marine Craft Hydrodynamics and Motion Control*, Wiley 2011, section 6.3).
//!
//! It is added to the link's spatial inertia before the articulated pass (`kn_articulation::Link::added`), so the
//! body's response to every force, row and contact is the heavier one, and the pass's bias force `v ×* (I v)` with the
//! added part is the Munk moment and the added Coriolis terms of Kirchhoff's equations (Fossen 2011, eq. 6.43). It
//! never enters the body's mass, so gravity does not weigh it: buoyancy and weight stay the hydrodynamics' and the
//! body's own. A body with added inertia is stepped by the general solver, as the packed one holds diagonal inertias.

use kn_body::{Place, Si};
use kn_math::DMat3;

use super::{BodyId, World};

/// A body's added inertia in its own axes, about its centre of mass, in the order of the marine literature (Fossen
/// 2011, eq. 6.7): the linear-linear block, the linear-angular block and the angular-angular block of
/// `M_A = [[A₁₁, A₁₂], [A₁₂ᵀ, A₂₂]]`, together symmetric and positive semidefinite.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AddedInertia {
    /// `A₁₁`, kg: force along the body's axes for its centre's acceleration.
    pub mass: DMat3,
    /// `A₁₂`, kg·m: force along the body's axes for its angular acceleration.
    pub coupling: DMat3,
    /// `A₂₂`, kg·m²: moment about the body's axes for its angular acceleration.
    pub inertia: DMat3,
}

impl AddedInertia {
    /// None.
    pub const NONE: Self = Self { mass: DMat3::ZERO, coupling: DMat3::ZERO, inertia: DMat3::ZERO };

    /// As the engine's spatial inertia, angular first: `[[A₂₂, A₁₂ᵀ], [A₁₂, A₁₁]]`.
    fn spatial(&self) -> Si {
        Si { aa: self.inertia, al: self.coupling.transpose(), ll: self.mass }
    }

    /// Whether it is finite, symmetric to rounding and positive semidefinite: its linear block, and the Schur
    /// complement of its angular block, `A₂₂ − A₁₂ᵀ A₁₁⁻¹ A₁₂`, with nothing negative beyond rounding (Boyd and
    /// Vandenberghe, *Convex Optimization*, 2004, appendix A.5.5). A linear block that is singular is taken with a
    /// rounding's regularisation.
    fn is_valid(&self) -> bool {
        let blocks = [self.mass, self.coupling, self.inertia];
        if blocks.iter().any(|m| !m.to_cols_array().iter().all(|x| x.is_finite())) {
            return false;
        }
        let trace = |m: DMat3| m.x_axis.x.abs() + m.y_axis.y.abs() + m.z_axis.z.abs();
        let scale = kn_math::det::max(trace(self.mass) + trace(self.inertia), f64::MIN_POSITIVE);
        let tiny = 1e-12 * scale;
        let symmetric = |m: DMat3| (m - m.transpose()).to_cols_array().iter().all(|x| x.abs() <= tiny);
        if !(symmetric(self.mass) && symmetric(self.inertia)) {
            return false;
        }
        let lowest = |m: DMat3| kn_math::symmetric_eigen(m).0.min_element();
        let ll = self.mass + DMat3::IDENTITY * tiny;
        let schur = self.inertia - self.coupling.transpose() * ll.inverse() * self.coupling;
        lowest(self.mass) >= -tiny && lowest((schur + schur.transpose()) * 0.5) >= -tiny
    }
}

impl World {
    /// Sets `body`'s added inertia ([`AddedInertia::NONE`] for none). Its mass, pose and velocity are unchanged.
    /// Returns `false`, changing nothing, for a body that does not move (static, removed, never made) or an added
    /// inertia that is not finite, symmetric and positive semidefinite; that refusal is counted ([`World::refused`]).
    pub fn set_added_inertia(&mut self, body: BodyId, added: AddedInertia) -> bool {
        let Some(b) = self.bodies.get(body.0) else { return false };
        let (Place::Link { tree, link }, rider) = (b.place, b.rider) else {
            self.refused += 1;
            return false;
        };
        if !added.is_valid() {
            self.refused += 1;
            return false;
        }
        let spatial = added.spatial();
        if spatial == Si::ZERO {
            self.added.remove(&body.0);
        } else {
            self.added.insert(body.0, spatial);
        }
        if rider.is_some() {
            // A rider's is its composite's: made again with it.
            self.explode_of(body.0);
        } else if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link)) {
            l.added = spatial;
        }
        self.edits += 1;
        self.active.mass_edits += 1;
        // The packed bodies' state no longer matches the trees.
        self.lone.resident = false;
        if let Some(t) = self.trees.get_mut(tree) {
            t.asleep = false;
            t.still_time = 0.0;
            t.poked = true;
        }
        true
    }
}
