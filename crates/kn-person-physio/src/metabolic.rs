//! The metabolic rate of what a person does (`person-physiology-camera.md` §1.1).
//!
//! - [`walking`]: Pandolf, Givoni & Goldman's (1977) load-carriage equation, with the terrain factor `η`.
//! - [`running`]: the ACSM running equation above 2.2 m/s, where Pandolf's walking equation no longer holds.
//! - [`locomotion`]: the one or the other by the speed.
//! - [`Surface`]: Pandolf's terrain factors, and snow's by its depth (Pandolf, Haisman & Goldman 1976).
//! - [`total`]: locomotion, rest and arm work through muscle's 25 % efficiency.

mod rate;
mod terrain;

pub use rate::{MUSCLE_EFFICIENCY, Posture, RUN_ABOVE, isometric, locomotion, oxygen_power, running, total, walking};
pub use terrain::Surface;

#[cfg(test)]
mod tests;
