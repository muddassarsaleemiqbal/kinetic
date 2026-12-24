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
use kn_math::{DMat3, DVec3};

use super::{BodyId, World};

/// A body's added inertia in its own axes, about its centre of mass, in the order of the marine literature (Fossen
/// 2011, eq. 6.7): the linear-linear block, the linear-angular block and the angular-angular block of
/// `M_A = [[A₁₁, A₁₂], [A₁₂ᵀ, A₂₂]]`, together symmetric and positive semidefinite.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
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

    /// The momentum of the water it is, its body's centre moving at `velocity` and turning at `spin` (body axes): along
    /// them, and about its centre.
    #[must_use]
    pub fn momentum(&self, velocity: DVec3, spin: DVec3) -> (DVec3, DVec3) {
        (self.mass * velocity + self.coupling * spin, self.coupling.transpose() * velocity + self.inertia * spin)
    }

    /// As the engine's spatial inertia, angular first: `[[A₂₂, A₁₂ᵀ], [A₁₂, A₁₁]]`.
    fn spatial(&self) -> Si {
        Si { aa: self.inertia, al: self.coupling.transpose(), ll: self.mass }
    }

    /// Whether it is finite, symmetric to rounding and positive semidefinite: its linear block, and the Schur
    /// complement of its angular block, `A₂₂ − A₁₂ᵀ A₁₁⁻¹ A₁₂`, with nothing negative beyond rounding (Boyd and
    /// Vandenberghe, *Convex Optimization*, 2004, appendix A.5.5). A linear block that is singular is taken with a
    /// rounding's regularisation.
    pub(super) fn is_valid(&self) -> bool {
        is_symmetric_psd(self.mass, self.coupling, self.inertia)
    }
}

/// Whether the 6 × 6 `[[A₁₁, A₁₂], [A₁₂ᵀ, A₂₂]]` of the blocks `mass` (`A₁₁`), `coupling` (`A₁₂`) and `inertia` (`A₂₂`)
/// is finite, symmetric to rounding and positive semidefinite (for an added inertia, and for a damping:
/// `world/damping.rs`).
pub(super) fn is_symmetric_psd(mass: DMat3, coupling: DMat3, inertia: DMat3) -> bool {
    let blocks = [mass, coupling, inertia];
    if blocks.iter().any(|m| !m.to_cols_array().iter().all(|x| x.is_finite())) {
        return false;
    }
    if blocks.iter().all(|&m| m == DMat3::ZERO) {
        // None: valid, and the scale below would be zero (its regularised inverse infinite, `0 × ∞` NaN).
        return true;
    }
    let trace = |m: DMat3| m.x_axis.x.abs() + m.y_axis.y.abs() + m.z_axis.z.abs();
    let scale = kn_math::det::max(trace(mass) + trace(inertia), f64::MIN_POSITIVE);
    let tiny = 1e-12 * scale;
    let symmetric = |m: DMat3| (m - m.transpose()).to_cols_array().iter().all(|x| x.abs() <= tiny);
    if !(symmetric(mass) && symmetric(inertia)) {
        return false;
    }
    let lowest = |m: DMat3| kn_math::symmetric_eigen(m).0.min_element();
    let ll = mass + DMat3::IDENTITY * tiny;
    let schur = inertia - coupling.transpose() * ll.inverse() * coupling;
    lowest(mass) >= -tiny && lowest((schur + schur.transpose()) * 0.5) >= -tiny
}

impl World {
    /// Sets `body`'s added inertia ([`AddedInertia::NONE`] for none). Its mass, pose and velocity are unchanged.
    /// Returns `false`, changing nothing, for a body that does not move (static, removed, never made) or an added
    /// inertia that is not finite, symmetric and positive semidefinite; that refusal is counted ([`World::refused`]).
    pub fn set_added_inertia(&mut self, body: BodyId, added: AddedInertia) -> bool {
        self.set_spatial(body, added.is_valid().then(|| added.spatial()), Hook::Added)
    }

    /// Sets `body`'s added inertia or damping ([`Hook`]) to `spatial`, in its own axes about its centre (`None` for
    /// one refused): stored by body, and on its link unless it rides a composite, which is made again with it.
    pub(super) fn set_spatial(&mut self, body: BodyId, spatial: Option<Si>, hook: Hook) -> bool {
        let bi = self.at(body);
        let Some(b) = self.bodies.get(bi) else { return false };
        let (Place::Link { tree, link }, rider) = (b.place, b.rider) else {
            self.refused += 1;
            return false;
        };
        let Some(spatial) = spatial else {
            self.refused += 1;
            return false;
        };
        let map = match hook {
            Hook::Added => &mut self.added,
            Hook::Damping => &mut self.damping,
        };
        if spatial == Si::ZERO {
            map.remove(&bi);
        } else {
            map.insert(bi, spatial);
        }
        if rider.is_some() {
            // A rider's is its composite's: made again with it.
            self.explode_of(bi);
        } else if let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link)) {
            match hook {
                Hook::Added => l.added = spatial,
                Hook::Damping => l.damping = spatial,
            }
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

/// Which of a body's spatial hooks [`World::set_spatial`] sets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Hook {
    /// Its added inertia ([`AddedInertia`]).
    Added,
    /// Its damping (`world/damping.rs`).
    Damping,
}
