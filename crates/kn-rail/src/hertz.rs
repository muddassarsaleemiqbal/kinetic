//! Hertz's elastic contact of two bodies, as a wheel on a rail (Hertz 1882; Johnson, *Contact Mechanics*, 1985, §4.2).
//!
//! With relative curvatures `A < B` (half the sums of the two bodies' principal curvatures in the two directions),
//! the contact is an ellipse with semi-axes `a ≥ b`, `a` across the direction of the smaller curvature, eccentricity
//! `e² = 1 − b²/a²`, and (Johnson eqs. 3.68 and 4.39):
//!
//! ```text
//! B / A = ((a²/b²) E(e) − K(e)) / (K(e) − E(e))
//! a³    = 3 N (K − E) / (2π E* e² A)
//! δ     = 3 N K / (2π a E*)              p₀ = 3 N / (2π a b)
//! ```
//!
//! `K` and `E` are the complete elliptic integrals, by the arithmetic–geometric mean (Abramowitz & Stegun §17.6), and
//! `E*` the contact modulus `1 / ((1 − ν₁²)/E₁ + (1 − ν₂²)/E₂)`. As `e → 0` it is the circle `a³ = 3 N R / (4 E*)`.

mod elliptic;
mod patch;
#[cfg(test)]
mod tests;

pub use elliptic::{complete, difference};
pub use patch::{Patch, Shape, contact_modulus, patch, patch_of, shape};
