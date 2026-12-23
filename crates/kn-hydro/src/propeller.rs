//! Marine propellers (`docs/design/air-water-hydro.md` §5.1): a Wageningen B-series screw's open-water thrust and
//! torque, cut back by back cavitation past Burrill's limits and by air drawn down when the disc breaks the surface.
//!
//! - [`table`]: the B-series polynomials' published coefficients.
//! - [`series`]: a screw's `K_T`, `K_Q` and efficiency, and its thrust and torque at a shaft speed and inflow.
//! - `quadrant`, `angles`: the same with the screw stopped, turning astern, or the water from astern, from the
//!   B-series' measured four-quadrant series.
//! - [`cavitation`]: the cavitation number and thrust loading at 0.7 R, the back-cavitation extent they give on
//!   Burrill's diagram, and the thrust kept.
//! - [`ventilation`]: what is left of it near the surface, where it makes waves, comes out of the water and draws air down.
//! - [`duct`]: a Ka4-70 screw in a nozzle 19A, the whole and the nozzle's part, in all four quadrants.
//! - [`tunnel`]: what way on takes from a thruster's push.
//! - [`slipstream`]: the jet behind the disc by momentum theory, which a rudder sits in.

mod angles;
pub mod cavitation;
pub mod duct;
mod nozzle;
pub mod pitting;
mod quadrant;
mod screw;
pub mod series;
pub mod slipstream;
pub mod table;
pub mod tunnel;
pub mod ventilation;

pub use cavitation::{Immersion, back_cavitation, cavitation_number, thrust_kept};
pub use duct::Ducted;
pub use pitting::Pitting;
pub use screw::Screw;
pub use series::{BSeries, Loads, MOST_ADVANCE};
pub use slipstream::{Slipstream, slipstream};
pub use tunnel::{jet_speed, push_left};
pub use ventilation::{Working, kept_near, near_surface};

#[cfg(test)]
mod tests;
