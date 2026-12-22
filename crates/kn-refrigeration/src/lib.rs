//! Refrigeration (`docs/catalogue/thermal.md`: `ac_compressor`, `refrigerant_component`; plan 1.15): what cools a cab, a coach or a cold box.
//!
//! The crate is the refrigerant's circuit alone: its caller gives it a shaft's speed and the air on its two coils, and gets that air back
//! cooled and dried, with the torque the shaft must turn. Joining it to a cab is `kn-couple-weather`'s.

pub mod circuit;
pub mod fluid;

pub use circuit::{Blown, Circuit, CircuitSpec, Coil, Compressor, Reading, Runs, Valve};
