//! Dry crop in a round baler (`docs/catalogue/farm.md`, Crop tools).
//!
//! - [`Crop`]: hay or straw, by the pressure it pushes back with as it is pressed together.
//! - [`Pickup`] and [`Channel`]: the tines that lift the swath, and the rotor that feeds it on through a channel it can block.
//! - [`Chamber`]: a ring of rollers that turns the bale and presses it once it fills them.
//! - [`Net`] and [`Bale`]: what holds the bale once it is out, how far it springs out against that, and how hard it is to roll.

mod bale;
mod chamber;
mod crop;
mod feed;

pub use bale::{Bale, Net};
pub use chamber::Chamber;
pub use crop::Crop;
pub use feed::{Channel, Pickup};
