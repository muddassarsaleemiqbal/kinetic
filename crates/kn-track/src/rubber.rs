//! Rubber tracks (`tracks.md` §6.2): a band of rubber round steel cords, on steel cores at the drive's pitch.
//!
//! What sets a rubber track apart from a steel chain is three things, each a closed form here:
//! - a friction-driven band (an agricultural tractor's drum) passes force only up to Euler–Eytelwein's capstan limit;
//! - the cords stretch, so the band's tension follows its stretch round the wheels rather than a catenary's sag;
//! - its guide lugs are shallow, so it comes off at a smaller sideways load (the same Nadal limit as a steel flange,
//!   [`crate::detrack::held_on`], at its own angle).
//!
//! Its ground pressure is the steel track's model ([`crate::pressure`]) with the steel cores' pitch as the rigid length
//! under each wheel: the cores span the band's width and the rubber between them is the free span
//! (`docs/decisions.md` §233).

mod band;
#[cfg(test)]
mod tests;

pub use band::{Band, Cords, capstan_limit, friction_drive};
