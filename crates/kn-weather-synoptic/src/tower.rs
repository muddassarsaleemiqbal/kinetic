//! The towers in a sky of cumulus (`weather-synoptic.md` §3.2's convective channel): where the air's convective energy lifts part of the low deck far
//! over the rest, to a cumulus congestus of a few kilometres or a thunderstorm's cumulonimbus up to the tropopause.
//!
//! - **Its top** goes up with the energy: 2 km, the low deck's own, at none, 6 km at 400 J/kg, where thunder begins, and 12 at 2,400 and over, the
//!   mid-latitudes' tropopause.
//! - **Its share of the sky:** two fifths of the low deck's at 2,400 J/kg and less by the energy's root, about as updraughts go (estimates: a
//!   storm's core is some kilometres across in tens of kilometres of its cloud).
//! - **Its water:** 0.2 g/m³ through its depth, 2 kg/m² for one of 10 km (the table's most, a storm's).

use kn_math::det;
use kn_units::{KilogramsPerSquareMeter, Meters};

use crate::Sample;

/// The energies, J/kg, a cloud's top is known at, and those tops, m over the ground.
const TOPS: [(f64, f64); 3] = [(0.0, 2_000.0), (400.0, 6_000.0), (2_400.0, 12_000.0)];
/// The least energy that makes a tower of a heap, J/kg: a top of three kilometres.
const LEAST: f64 = 100.0;
/// The most of a low deck that is towers.
const SHARE: f64 = 0.4;
/// Their water, kg/m³.
const HOLDS: f64 = 2.0e-4;

/// The towers over a place.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Towers {
    /// The share of the sky they cover.
    pub cover: f64,
    /// Their tops, over the ground.
    pub top: Meters,
    /// Their water path, from `base` up.
    pub water: KilogramsPerSquareMeter,
}

/// How high a cloud goes up over the ground in air of convective energy `energy`, J/kg.
#[must_use]
pub fn top(energy: f64) -> Meters {
    let [(none, low), (thunder, high), (most, tropopause)] = TOPS;
    let up = if energy < thunder {
        low + (high - low) * det::max(energy - none, 0.0) / (thunder - none)
    } else {
        high + (tropopause - high) * det::min((energy - thunder) / (most - thunder), 1.0)
    };
    Meters::new(up)
}

/// The towers in `weather`'s low deck, whose base is at `base`; none in air too stable for them.
#[must_use]
pub fn towers(weather: &Sample, base: Meters) -> Option<Towers> {
    let (energy, [low, ..]) = (weather.energy.value(), weather.cloud);
    if energy < LEAST || low <= 0.0 {
        return None;
    }
    let top = top(energy);
    let cover = low * SHARE * det::sqrt(det::min(energy / TOPS[2].0, 1.0));
    let deep = det::max(top.value() - base.value(), 0.0);
    Some(Towers { cover, top, water: KilogramsPerSquareMeter::new(HOLDS * deep) })
}

#[cfg(test)]
mod tests {
    use super::top;

    /// Thunder starts at tops of 6 km and grows to the tropopause's 12; between, 1,400 J/kg goes to 9.
    #[test]
    fn a_top_goes_up_with_the_energy() {
        let tops = [0.0, 200.0, 400.0, 1_400.0, 2_400.0, 4_000.0].map(|e| top(e).value());
        assert_eq!(tops, [2_000.0, 4_000.0, 6_000.0, 9_000.0, 12_000.0, 12_000.0]);
    }
}
