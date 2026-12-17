//! De-tracking (`tracks.md` §6.1): a track comes off its idler or sprocket when the sideways load at that end beats
//! what the chain's tension holds it on the wheel's flange with. This is the analytic belt's reduced form; at full
//! detail it is the links' own contact with the flanges, and TR-05 checks both tiers derail in the same case.

mod climb;
mod nadal;
#[cfg(test)]
mod tests;

pub use climb::{Climb, Guide};
pub use nadal::{held_on, wrap_load};
