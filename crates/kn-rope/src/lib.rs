//! Ropes over sheaves and drums (plan, section 5.1): a rope is straight spans between the rims it touches, each a
//! one-sided elastic row in its machine's solve, instead of a chain of rigid links.
//!
//! - [`tangent`]: where a span meets its rims, and the angle it wraps each.
//! - [`Rope`]: its nodes and spans, the free lengths moved with the rims' turning and the tangent points' travel,
//!   and each span's stretch and soft-row coefficients.
//! - [`Spool`]: a drum's layers and the radius at which it pays out.
//! - Wrap friction on rims the rope slides over (`capstan.rs`).
//! - [`TwoBlock`]: an anti-two-block switch, a sensor read from a span's length for the controls.
//!
//! It depends only on `kn-units`, `kn-math` and `kn-body` (for [`Pose`](kn_body::Pose)). No Bevy.

mod capstan;
mod desc;
mod limit;
mod rope;
mod spool;
pub mod tangent;

pub use desc::{Anchor, Drum, Grip, RopeDesc, Sense, Sheave};
pub use limit::TwoBlock;
pub use rope::{Node, Place, Rope, Segment, Span};
pub use spool::Spool;
