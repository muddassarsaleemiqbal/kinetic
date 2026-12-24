//! Deterministic maths for the simulation.
//!
//! - **Vectors and rotations:** `glam`'s f64 types, re-exported. The workspace builds glam with its `libm` feature,
//!   so every trigonometric call inside glam goes through pure-Rust `libm` and gives the same bits on every platform.
//! - [`rotation_vector`], [`angle_about`]: quaternion logarithms that stay finite near the identity.
//! - [`Complex`]: complex numbers for AC phasors.
//! - [`fft`], [`fft_grid`]: a deterministic radix-2 fast Fourier transform, of a line or a grid.
//! - [`noise`]: stateless counter noise, uniform and Gaussian, keyed by seed, object, step and channel.
//! - [`symmetric_eigen`]: a symmetric 3×3 matrix's eigenvalues and eigenvectors (a composite body's principal axes).
//! - [`UnionFind`]: disjoint sets named by their lowest member, for islands, groups and components.
//! - [`halved_by`]: halving to where a rising function crosses nought, to the bits of every look with a few of them.
//! - [`profile`]: the phase timer and work counts, compiled in only with the `profile` feature.
//! - [`det`]: deterministic scalar functions for simulation code. Use these, never the `f64` inherent methods, which
//!   call each platform's own maths library.
//!
//! Basic arithmetic, `sqrt` and `mul_add` are exactly specified by IEEE 754 and are already identical everywhere.

mod complex;
pub mod det;
mod eigen;
mod fft;
mod halving;
pub mod noise;
pub mod profile;
mod rotation;
mod sets;

pub use complex::Complex;
pub use eigen::symmetric_eigen;
pub use fft::{fft, fft_grid};
pub use halving::{halved, halved_by, halved_near};
pub use rotation::{angle_about, rotation_vector};
pub use sets::UnionFind;

pub use glam::{DMat3, DQuat, DVec3};
