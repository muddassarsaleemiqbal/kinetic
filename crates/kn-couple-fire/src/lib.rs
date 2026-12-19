//! Fire made real in the world (`damage-wear-impacts.md` §7; plan 1.27).
//!
//! - [`fire`]: a burning pool in the world: lit only when fuel, oxygen and heat meet, knocked down by powder (and lit
//!   again by a surface still past the fuel's autoignition), smothered by foam, starved by a room's oxygen.
//! - [`plume`]: the gas over it, by Heskestad's flame height and plume, and the radiant heat on a part near it by
//!   Modak's point source, put into that part's heat network as a real heat source.
//! - [`steel`]: a welded steel joint over a fire, its steel heating in the plume's gas and its weld's strength falling
//!   by EN 1993-1-2 until the world breaks it.
//!
//! No Bevy.

pub mod fire;
pub mod plume;
pub mod steel;

pub use fire::{Agent, Fire};
pub use plume::{Exposed, Plume, radiant_flux};
pub use steel::SteelJoint;
