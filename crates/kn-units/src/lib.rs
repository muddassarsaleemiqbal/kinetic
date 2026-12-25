//! Physical quantities as zero-cost, dimension-checked newtypes.
//!
//! Every quantity in Kinetic's simulation is one of these types, never a bare `f64` (CLAUDE.md, rule 6). Each wraps
//! an `f64` in SI units (`#[repr(transparent)]`, so it costs nothing at runtime). Only physically meaningful
//! arithmetic compiles:
//!
//! ```
//! use kn_units::{Kilograms, MetersPerSecondSquared, Newtons};
//!
//! let f: Newtons = Kilograms::new(10.0) * MetersPerSecondSquared::new(9.81);
//! assert!(f.is_close(Newtons::new(98.1), 1e-12));
//! ```
//!
//! - **Explicit relations only.** Each product or quotient between two quantities is declared once in `relations`.
//! - **Ambiguous dimensions are explicit methods.** Torque and energy are both N·m; [`Newtons::torque_at`] and
//!   [`Newtons::work_over`] say which one you mean.
//! - **Affine temperature.** [`Kelvin`] is absolute and [`DeltaKelvin`] a difference.
//! - **Deterministic on every platform.** `min`, `max` and `clamp` are defined here, not delegated to `f64::min` and
//!   `f64::max` (which may return either signed zero). Any NaN input gives NaN.
//! - **No panics,** including `clamp` with inverted bounds.

#[macro_use]
mod quantity;
mod quantities;
mod relations;
mod temperature;
mod whole;

pub use quantities::*;
pub use quantity::Quantity;
pub use temperature::Kelvin;
pub use whole::{floor, floor_i64, floor_u64};

#[cfg(test)]
mod tests;
