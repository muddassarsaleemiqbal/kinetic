//! The workspace's structural checks, run as tests on every `just ci` (plan, section 19.2).
//!
//! - [`layers`](../layers.txt): every crate depends only down the layer table, solvers never on Bevy, and every
//!   workspace crate is in the table. It reads `cargo metadata --no-deps`, so it costs a fraction of a second.
//!
//! The crate has no code of its own: its tests are the checks. It depends on nothing in the workspace.

#[cfg(test)]
mod layers;
