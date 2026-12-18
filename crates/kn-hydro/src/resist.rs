//! A displacement hull's calm-water resistance from its principal particulars (§4.2): the ITTC 1957 friction line
//! scaled by a form factor, and Holtrop & Mennen's regression for the wave-making part, whose steep rise towards hull
//! speed is the "hump" a displacement hull cannot push through.
//!
//! - [`hull`]: the particulars the formulas read, and the water they move through.
//! - [`measure`]: those particulars measured from the wetted shell, so a built hull needs nothing typed in.
//! - [`friction`]: the ITTC 1957 line and the viscous resistance `(1 + k) ½ ρ V² S (C_F + ΔC_F)`.
//! - [`wave`]: Holtrop & Mennen's form factor `1 + k₁` and wave-making resistance `R_W`.

pub mod friction;
pub mod hull;
pub mod measure;
pub mod wave;

pub use friction::{friction_line, viscous};
pub use hull::{Hull, Water};
pub use measure::measure;
pub use wave::{form_factor, wave_making};

#[cfg(test)]
mod tests;
