//! Wear made real in the networks (plan 1.28; `damage-wear-wear-faults.md` §2.2, §2.5 and §2.9): no health bar, only
//! the elements a worn part changes.
//!
//! - [`leak`]: a hose's weep or burst as an orifice from its line to the atmosphere.
//! - [`vapour`]: wet brake fluid boiling in a hot caliper as a vapour pocket in the caliper's volume.
//! - [`contact`]: a relay's contacts eroding with every switching and welding on an inrush.
//! - [`fuse`]: a fuse in its holder as a workshop service insert ([`kn_fault`]).

pub mod contact;
pub mod fuse;
pub mod leak;
pub mod vapour;

pub use contact::RelayWear;
pub use fuse::FuseSlot;
pub use leak::Leak;
pub use vapour::VapourLock;

#[cfg(test)]
mod tests;
