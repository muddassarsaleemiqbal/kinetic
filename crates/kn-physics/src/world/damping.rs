//! A body's linear damping (`docs/design/consistency.md` §2, `BodyDamping`): the part of a fluid's force that grows
//! with the body's motion, a hull's viscous and wave damping in water or a wing's in air, `F(v) = F₀ − C (v − v₀)`
//! (Fossen, *Handbook of Marine Craft Hydrodynamics and Motion Control*, Wiley 2011, section 6.4; Etkin and Reid,
//! *Dynamics of Flight*, 3rd ed., Wiley 1996, chapter 5, the stability derivatives).
//!
//! Only the symmetric positive semidefinite part of `C` is taken here, implicitly: it is folded into the link's
//! articulated inertia as `h C` and its bias force as `C v₀`, as a joint damper is (`kn_articulation`, `dynamics.rs`),
//! never as solver rows, so a light, wide body in a stiff fluid (`c h / m` of 21 for a 1 kg, 0.5 m² plate at 5 m/s,
//! `air-water.md` §1) is stable at any step. The rest of the linearisation, and `F₀ + C v₀`, is the caller's explicit
//! force (`air-water-aero.md` §6.1): forcing a real Jacobian symmetric would erase galloping and stall flutter. A
//! damped body is stepped by the general solver, as the packed one holds no damping.

use kn_math::DMat3;

use super::added::{Hook, is_symmetric_psd};
use super::{BodyId, World};
use kn_body::Si;

/// A body's damping in its own axes, about its centre of mass, in the blocks of the marine literature (Fossen 2011,
/// eq. 6.52): the wrench on its motion `(v, ω)` is `−[[D₁₁, D₁₂], [D₁₂ᵀ, D₂₂]] (v, ω)`, together symmetric and
/// positive semidefinite.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyDamping {
    /// `D₁₁`, N·s/m: force along the body's axes for its centre's velocity.
    pub linear: DMat3,
    /// `D₁₂`, N·s: force along the body's axes for its angular velocity.
    pub coupling: DMat3,
    /// `D₂₂`, N·m·s/rad: moment about the body's axes for its angular velocity.
    pub angular: DMat3,
}

impl BodyDamping {
    /// None.
    pub const NONE: Self = Self { linear: DMat3::ZERO, coupling: DMat3::ZERO, angular: DMat3::ZERO };

    /// As the engine's spatial matrix, angular first: `[[D₂₂, D₁₂ᵀ], [D₁₂, D₁₁]]`.
    fn spatial(&self) -> Si {
        Si { aa: self.angular, al: self.coupling.transpose(), ll: self.linear }
    }
}

impl World {
    /// Sets `body`'s damping ([`BodyDamping::NONE`] for none). Returns `false`, changing nothing, for a body that does
    /// not move (static, removed, never made) or a damping that is not finite, symmetric and positive semidefinite;
    /// that refusal is counted ([`World::refused`]).
    pub fn set_body_damping(&mut self, body: BodyId, damping: BodyDamping) -> bool {
        let valid = is_symmetric_psd(damping.linear, damping.coupling, damping.angular);
        self.set_spatial(body, valid.then(|| damping.spatial()), Hook::Damping)
    }
}
