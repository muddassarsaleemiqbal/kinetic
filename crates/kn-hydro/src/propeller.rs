//! Marine propellers (`docs/design/air-water-hydro.md` §5.1): a Wageningen B-series screw's open-water thrust and
//! torque, cut back by back cavitation past Burrill's limits and by air drawn down when the disc breaks the surface.
//!
//! - [`table`]: the B-series polynomials' published coefficients.
//! - [`series`]: a screw's `K_T`, `K_Q` and efficiency, and its thrust and torque at a shaft speed and inflow.
//! - `quadrant`, `angles`: the same with the screw stopped, turning astern, or the water from astern, from the
//!   B-series' measured four-quadrant series.
//! - [`cavitation`]: the cavitation number and thrust loading at 0.7 R, the back-cavitation extent they give on
//!   Burrill's diagram, and the thrust kept.
//! - [`ventilation`]: the share of the disc under the water.
//! - [`slipstream`]: the jet behind the disc by momentum theory, which a rudder sits in.

mod angles;
pub mod cavitation;
mod quadrant;
pub mod series;
pub mod slipstream;
pub mod table;
pub mod ventilation;

pub use cavitation::{Immersion, back_cavitation, cavitation_number, thrust_kept};
pub use series::{BSeries, Loads, MOST_ADVANCE};
pub use slipstream::{Slipstream, slipstream};
pub use ventilation::submerged_share;

#[cfg(test)]
mod tests;
