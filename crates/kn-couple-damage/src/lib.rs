//! Wear made real in the networks and the world (plan 1.26, 1.28; `damage-wear-wear-faults.md` §2.2, §2.5 and §2.9): no
//! health bar, only the elements a worn part changes.
//!
//! - [`leak`]: a hose's weep or burst as an orifice from its line to the atmosphere.
//! - [`vapour`]: wet brake fluid boiling in a hot caliper as a vapour pocket in the caliper's volume.
//! - [`contact`]: a relay's contacts eroding with every switching and welding on an inrush.
//! - [`fatigue`]: a welded body's weld toes tired by the loads the world puts on it, its frame ringing under them.
//! - [`pin`]: a pin worn loose in its bush by the load it carries and the way it turns, so that it knocks.
//! - [`rust`]: a joint's member and a steel pipe losing wall to the air, until they break or burst.
//! - [`seal`]: a cylinder's worn seals as the gaps its oil passes them by, so that a load it holds sinks.
//! - [`fuse`]: a fuse in its holder as a workshop service insert ([`kn_fault`]).

pub mod contact;
pub mod fatigue;
pub mod fuse;
pub mod leak;
pub mod pin;
pub mod rust;
pub mod seal;
pub mod vapour;

pub use contact::RelayWear;
pub use fatigue::{Hold, Port, WeldFatigue, WeldedFrame};
pub use fuse::FuseSlot;
pub use leak::Leak;
pub use pin::WornPin;
pub use rust::{RustedMember, RustedPipe, thinned};
pub use seal::WornSeals;
pub use vapour::VapourLock;

#[cfg(test)]
mod tests;
