//! Deterministic maths for the simulation.
//!
//! - **Vectors and rotations:** `glam`'s f64 types, re-exported. The workspace builds glam with its `libm` feature,
//!   so every trigonometric call inside glam goes through pure-Rust `libm` and gives the same bits on every platform.
//! - [`rotation_vector`], [`angle_about`]: quaternion logarithms that stay finite near the identity.
//! - [`det`]: deterministic scalar functions for simulation code. Use these, never the `f64` inherent methods, which
//!   call each platform's own maths library.
//!
//! Basic arithmetic, `sqrt` and `mul_add` are exactly specified by IEEE 754 and are already identical everywhere.

pub mod det;
mod rotation;

pub use rotation::{angle_about, rotation_vector};

pub use glam::{DMat3, DQuat, DVec3};
