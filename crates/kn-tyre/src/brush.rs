//! The anisotropic brush (`tyres.md` §2.3): a row of bristles along a parabolic pressure, each adhering until its
//! stress meets the friction of the load on it and then sliding, integrated over the patch in closed form (Pacejka,
//! *Tire and Vehicle Dynamics*, 3rd ed., 2012, §3.2; Svendenius, *Tire Modeling and Friction Estimation*, Lund, 2007,
//! §3.2–3.3; Gim & Nikravesh, *Int. J. Vehicle Design* 11–12, 1990–1991).
//!
//! The slip is the theoretical slip `σ = (v_slip) / V_r`, the slip velocity of the tread base over its rolling
//! transport speed (Pacejka §2.2: `σ_x = κ / (1 + κ)`, `σ_y = tan α / (1 + κ)`). Its inverse, the slip that carries a
//! given force, is closed form too ([`Brush::slip_for`]); the series row of [`crate::relax`] uses it and its slope.

mod inverse;
mod law;
mod peak;
mod savkoor;
mod slip;
#[cfg(test)]
mod tests;

pub use law::{Brush, BrushForce};
pub use peak::{Axis, static_friction};
pub use savkoor::Savkoor;
pub use slip::Slip;
