//! Fire made real in the world (`damage-wear-impacts.md` §7; plan 1.27).
//!
//! - [`fire`]: a burning pool in the world: lit only when fuel, oxygen and heat meet, knocked down by powder (and lit
//!   again by a surface still past the fuel's autoignition), smothered by foam, starved by a room's oxygen.
//! - [`plume`]: the gas over it, by Heskestad's flame height and plume, and the radiant heat on a part near it by
//!   Modak's point source, put into that part's heat network as a real heat source.
//! - [`flame`]: that gas leaning in the wind, and what falls on a thing anywhere round it.
//! - [`blaze`]: spills, tyres, plastic and battery packs that light each other, fed by leaks, in the wind.
//! - [`field`]: grass that burns square by square in the wind, up to a road or a wetted strip, and lights what stands in it.
//! - [`smoke`]: what that field's fire sends up, and what it hides.
//! - [`timber`]: conifers on that field, whose crowns take fire over it and throw burning flakes on ahead.
//! - [`steel`]: a welded steel joint over a fire, its steel heating in the plume's gas and its weld's strength falling
//!   by EN 1993-1-2 until the world breaks it.
//!
//! No Bevy.

pub mod blaze;
pub mod field;
pub mod fire;
pub mod flame;
pub mod plume;
pub mod smoke;
pub mod steel;
pub mod timber;

pub use blaze::{Blaze, Burning, Hosed, PackFire, Puddle, parting};
pub use field::{Alight, Field, Square};
pub use fire::{Agent, Fire};
pub use flame::Flame;
pub use plume::{Exposed, Plume, radiant_flux};
pub use smoke::{Billow, Smoke};
pub use steel::HeatedJoint;
pub use timber::{Conifer, Flake, Timber};
