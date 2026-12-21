//! The weather on the rails (`weather.md` §2; issue #149): a rail head's state for its adhesion (`kn_rail::creep`,
//! `rail.md` §3.1), read from the weather's cover where the track runs, as the road film sets a tyre's grip.
//!
//! A rail's running surface is polished steel with no texture to hold water below its top, so the first water on it,
//! rain or dew, wets it: a film over [`WET`] (a micrometre) gives the wet set. Ice and snow on the head give the wet set
//! too: a wheel's contact, at a gigapascal, melts frost and packed snow to a wet film under it, and `kn-rail` has no
//! cited set for an iced head (numbers that wait for a source, issue #113). Leaves come from the line's trees and the
//! season, which the weather does not keep: the caller says where a line is leafy, and leaves win over water (the
//! black film forms wet). Freshly sanded, a wet or leafy head takes the sanded set; sand on a dry head changes
//! nothing that the dry set does not already give.

use kn_rail::creep::Railhead;
use kn_weather::ground::Cover;

/// The least water on a rail head that wets it, kg/m² (one micrometre of film).
pub const WET: f64 = 1e-3;
/// The least ice or snow, as water, that leaves a wet film under a wheel, kg/m².
pub const FROZEN: f64 = 1e-3;

/// What the line holds besides the weather where a rail head is read.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Line {
    /// Leaves fallen and crushed on the head.
    pub leaves: bool,
    /// Sand just laid by a passing train's sanders.
    pub sanded: bool,
}

/// A rail head's state under `cover`, on a line holding `line`.
#[must_use]
pub fn rail_head(cover: &Cover, line: Line) -> Railhead {
    let wet = cover.film.water.value() > WET || cover.film.ice.value() > FROZEN || cover.snow.water.value() > FROZEN;
    match (line.leaves, wet, line.sanded) {
        (true, _, true) | (false, true, true) => Railhead::Sanded,
        (true, _, false) => Railhead::Leaves,
        (false, true, false) => Railhead::Wet,
        (false, false, _) => Railhead::Dry,
    }
}

#[cfg(test)]
mod tests;
