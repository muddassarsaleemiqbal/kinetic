//! A cup anemometer (`weather.md` §2, item 4; WTH-18 (b)): the horizontal wind `kn-atmo` gives at its cups, so one on
//! a crane's boom tip reads the boundary layer's stronger wind aloft, the gusts that pass and the wake of anything
//! upwind. A cup rotor turns with the horizontal wind's speed and ignores the vertical (its cosine response; ISO
//! 17713-1:2007 §3; Kristensen 1998, *Cup anemometer behavior in turbulent environments*, J. Atmos. Ocean. Technol.
//! 15). Its inertia's lag (a distance constant of a few metres) and its overspeeding in gusts are left out.

use kn_atmo::{Air, AtmoQuery, sample_atmo};
use kn_math::{DVec3, det};
use kn_units::{Meters, MetersPerSecond, Seconds};

use crate::lie::Lie;

/// The span the sample is taken over, m: a cup rotor's diameter.
const ROTOR: f64 = 0.15;

/// The wind speed a cup anemometer at `at` reads over land that lies as `land` does under it, in `air` at `now`.
#[must_use]
pub fn cup_wind(air: &Air<'_>, at: DVec3, land: &Lie, now: Seconds) -> MetersPerSecond {
    let query = AtmoQuery {
        pos: at,
        terrain_y: land.ground,
        orography: land.shape,
        char_span: Meters::new(ROTOR),
        exclude_emitter: None,
    };
    let wind = sample_atmo(air, &query, now).wind_vel;
    MetersPerSecond::new(det::hypot(wind.x, wind.z))
}

#[cfg(test)]
mod tests;
