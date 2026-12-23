//! Rain running over the ground the player works (`air-water-hydro.md` §2.4, `terrain.md` §3.8): the terrain's standing
//! water is `kn-water-surface`'s run-off inside a site, which moves it, cuts the ground under it and lets the soil down
//! where it slows. The water and the soil stay the terrain's: every nanometre and tick the run-off takes from a cell it
//! lays on another, holds in the water, or has let go over the site's edge. What the slopes above the site shed comes on over its edge.

mod above;
mod site;
mod soils;

#[cfg(test)]
mod tests;

pub use site::{Drainage, DrainageSaved};
pub use soils::erodible;
