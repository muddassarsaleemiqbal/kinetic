//! The walking gait as parameters, and where each foot goes (`person-motion-interaction.md` §1, §2.1).
//!
//! The design's motion matcher searches a bank of clips for the reference pose; no clip with a licence fit for a sold
//! product is in hand, so the gait starts as a small parametric one (`docs/decisions.md` §415): its step length and
//! cadence from the walking speed by the walk ratio, its footfalls planned one step ahead over the ground, each
//! checked against the step-height envelope, and the swing foot carried over whatever lies between.
//!
//! - [`Cadence`]: step length, step time and the share of it in the air, from the speed and the stature.
//! - [`plan`]: the next footfall: along the heading, across at the stance width, moved so the whole sole lands on
//!   one level, and refused past the 400 mm step (a mantle or a drop instead).
//! - [`swing`]: the swing foot's path, a cubic Hermite rise and fall clearing the highest ground under it by 6 cm.
//!
//! [`plan`]: crate::gait::plan
//! [`swing`]: crate::gait::swing

mod cadence;
pub mod plan;
mod run;
pub mod swing;

pub use cadence::{Cadence, WALK_RATIO};
pub use plan::{Envelope, Footfall, Ground, Sole, Step};
pub use run::{Running, SLOWEST as SLOWEST_RUN};
pub use swing::SwingPath;

#[cfg(test)]
mod tests;
