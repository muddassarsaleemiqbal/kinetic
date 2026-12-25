//! The workspace's structural checks, run as tests on every `just ci` (plan, section 19.2).
//!
//! - [`layers`](../layers.txt): every crate depends only down the layer table, solvers never on Bevy, and every
//!   workspace crate is in the table. It reads `cargo metadata --no-deps`, so it costs a fraction of a second.
//! - `lints`: every crate inherits the workspace's lint table, or (an audited `unsafe` boundary) copies it denying
//!   `unsafe_code` rather than forbidding it.
//! - `maths`: what is simulated takes its sines and powers from `kn_math::det` or `libm`, never from the platform's own.
//! - `places`: only `kn-shell`'s stage turns a place in the world into the renderer's single precision.
//! - `sizes`: no source file is over 800 lines.
//!
//! The crate has no code of its own: its tests are the checks. It depends on nothing in the workspace.

#[cfg(test)]
mod layers;
#[cfg(test)]
mod lints;
#[cfg(test)]
mod maths;
#[cfg(test)]
mod places;
#[cfg(test)]
mod sizes;
