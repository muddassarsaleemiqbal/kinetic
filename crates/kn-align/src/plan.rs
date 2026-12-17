//! The horizontal alignment: straights, arcs and clothoids in the world's plan (`x` and `z`, `y` being up).
//!
//! On every piece the heading is `θ(s) = θ₀ + κ₀ s + c s² / 2`, with `c` zero on a straight or an arc, and the
//! position is `∫ (cos θ, sin θ) ds`. A straight and an arc have it in closed form; a clothoid's is the Fresnel
//! integral, which [`quadrature`] gives to round-off by Gauss–Legendre panels short enough in heading
//! (Abramowitz & Stegun, *Handbook of Mathematical Functions*, 1964, §7.3 and §25.4.29).

mod alignment;
mod piece;
mod quadrature;
#[cfg(test)]
mod tests;

pub use alignment::{Plan, Projection};
pub use piece::{Piece, Pose, Sample};
