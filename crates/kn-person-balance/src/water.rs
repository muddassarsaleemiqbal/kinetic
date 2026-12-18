//! Wading and swimming (`person-body-balance.md` §3): how much of each segment is under water, the buoyancy and the
//! current's drag on it, when a current sweeps a wader off their feet, the depth regimes, and whether a floating
//! person's head clears the water.
//!
//! Each segment is taken as a cylinder along its local x axis ([`Piece`]): a capsule's cylinder and caps, a box with
//! the cross-section of its own area. The submerged share of a cylinder cut by a level plane has a closed form at any
//! tilt ([`Piece::submerged`]), so the share and the buoyancy are exact for the pieces and need no clipping.
//!
//! Every segment's volume is its mass over the body's density, 1,010 kg/m³ with the lungs inflated (§3): the whole
//! body's buoyancy fully submerged is then `ρ_w (m / ρ_body) g`, 776.0 N in fresh water and 796.2 N in the sea for
//! 80 kg (PER-07 (a)).

mod piece;
mod wade;

pub use piece::Piece;
pub use wade::{
    BODY_DENSITY, DRAG_COEFFICIENT, FRESH_WATER, LIFE_JACKET, Regime, SEA_WATER, Wading, float_level, full_buoyancy,
    regime,
};

#[cfg(test)]
mod tests;
