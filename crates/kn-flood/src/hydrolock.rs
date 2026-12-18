//! Water drawn in through an engine's air intake, and the cylinder it locks (`docs/design/air-water-hydro.md` §7.4).
//!
//! - [`Intake`]: the intake's mouth, placed on the machine, and the water it takes in. Under water it is an orifice
//!   on the head over its centre plus the manifold's vacuum, `Q = C_d A √(2 g (h + Δp/(ρ g)))`; partly under, a free
//!   weir over its lowest point, while the part above water still lets the engine breathe and holds the vacuum off.
//! - [`Induction`]: the water in the intake path. The duct and airbox hold a set volume first; past that, each
//!   cylinder's intake stroke draws in whatever has gathered since the stroke before.
//! - [`Cylinder`]: the slider-crank's geometry. Water drawn in beyond the clearance volume `V_c = V_d / (r_c − 1)`
//!   cannot be compressed (its bulk modulus is 2.2 GPa), so the piston meets it before top dead centre; the crank
//!   angle where it does, and the rod's force for a crank torque, are exact.
//! - [`buckling`]: Euler's load for a pinned rod, past which a locked cylinder bends its connecting rod.
//!
//! The engine's own rows (the piston's hard stop, the bent rod, the starved air path) are the coupling's, from these
//! sums (plan 1.19 and 1.24).

mod cylinder;
mod intake;

#[cfg(test)]
mod tests;

pub use cylinder::{Cylinder, buckling};
pub use intake::{Induction, Intake};
