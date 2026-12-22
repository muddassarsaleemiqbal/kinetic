//! Open water over the ground (`air-water.md` §3.1, `air-water-hydro.md` §2.2): a sea on its tide and its set-up, a lake or
//! a river lays its still surface over the terrain once a second. What stands under it fills with water: it bears by its
//! buoyant weight and its wet strength, wheels and soles wade in it, and a bank it stands against is held up by it until it
//! drains away. Single waves, a few seconds long, are too quick to fill or drain a bank and are left to the water.

use kn_terrain::{Terrain, WEATHER_EVERY};
use kn_units::Seconds;
use kn_water_surface::Water;

/// Lays `water` over `terrain` on the steps where the weather ticks, once a second; `true` where it did. Its ocean frame, if
/// it has one, must be the one for `now`.
pub fn soak(terrain: &mut Terrain, water: &Water<'_>, now: Seconds) -> bool {
    let due = terrain.steps().is_multiple_of(WEATHER_EVERY);
    if due {
        terrain.flood(|x, z, ground| water.still((x.value(), z.value()), ground, now));
    }
    due
}

#[cfg(test)]
mod tests;
