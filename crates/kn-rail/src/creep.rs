//! Creep forces: Polach's model on Kalker's linear theory (`rail.md` §2–3; plan 1.13).
//!
//! A rolling wheel slides a little at its contact: its creepages are the relative slip velocities over the rolling
//! speed, longitudinal `ξ_x`, lateral `ξ_y` and spin `φ`. At small creepage the tangential force is Kalker's linear
//! theory (Kalker 1967, 1990):
//!
//! ```text
//! F_x = −G a b C₁₁ ξ_x        F_y = −G a b (C₂₂ ξ_y + √(ab) C₂₃ φ)
//! ```
//!
//! with `a` the contact's semi-axis along the rolling direction and `b` across it. Polach's model (Polach, "Creep
//! forces in simulations of traction vehicles running on adhesion limit", *Wear* 258, 2005, eqs. 1–12) saturates it at
//! the friction limit `μ N` and lets the friction fall with the slip velocity `w`:
//!
//! ```text
//! μ(w) = μ₀ [(1 − A) e^(−B w) + A]                         w = V √(ξ_x² + ξ_y²)
//! ε_i  = (1/4) (G π a b C_ii / (μ N)) ξ_i                   ε = √(ε_x² + ε_y²)
//! F    = (2 μ N / π) [k_A ε / (1 + (k_A ε)²) + atan(k_S ε)]   F_i = −F ε_i / ε
//! ```
//!
//! As `ε → 0` with `k_A = k_S = 1` it is Kalker's linear theory exactly; in general its initial slope is
//! `(k_A + k_S)/2` of Kalker's (Polach eq. 12). Spin enters through Kalker's own coupling, as the lateral creepage
//! `ξ_y + √(ab) (C₂₃/C₂₂) φ`, so the linear limit holds for it too.

mod adhesion;
mod kalker;
mod polach;
#[cfg(test)]
mod tests;

pub use adhesion::{Adhesion, Railhead};
pub use kalker::{Kalker, kalker};
pub use polach::{Creep, Creepage, Rolling, STEEL_SHEAR, force, peak};
