//! An air dryer's desiccant: beads that take the vapour out of the air a compressor sends through them, and give it back
//! to a little of the dried air let through them the other way at the atmosphere's pressure while the compressor is
//! unloaded (a heatless dryer: Skarstrom, US patent 2,944,627, 1960; the Bosch *Automotive Handbook*, air dryers).
//!
//! The beads are a column of [`STAGES`], each in balance with the air that leaves it: a linear isotherm, the relative
//! humidity of that air the share of its capacity it holds. So the water stands at the column's wet end, moves up it as air
//! passes, and the air leaves dry until it reaches the far end; the purge enters there and drives it back. One stage alone,
//! its beads all alike, would pass on half the water however it was purged. A kilogram of air carries `r ≈ ε φ e_s / p`, so
//! expanded from `p` to `p_a` it carries `p / p_a` times as much: a purge of `p_a / p` of the air that was dried (absolute
//! pressures) takes the water back out, Skarstrom's rule, 11 % at 8 bar.
//!
//! Like [`Moisture`](super::Moisture), these are a part's own books beside the network, moved by the air that crossed it.

use kn_units::{Kelvin, Kilograms, Pascals};

use super::moisture::{mixing_ratio, saturation};

/// The stages of a cartridge's column, from the end the compressor's air comes in by.
const STAGES: usize = 12;

/// A dryer's cartridge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Dryer {
    /// What each stage can hold, kg.
    capacity: f64,
    held: [f64; STAGES],
}

impl Dryer {
    /// A fresh cartridge that holds `capacity` of water when full: about a fifth of its beads' mass for a molecular sieve
    /// or silica gel.
    #[must_use]
    pub fn new(capacity: Kilograms) -> Self {
        let each = capacity.value() / f64::from(u32::try_from(STAGES).unwrap_or(1));
        Self { capacity: kn_math::det::max(each, f64::MIN_POSITIVE), held: [0.0; STAGES] }
    }

    /// Dries `air` on its way to the reservoirs, carrying `ratio` kg of vapour a kg, at an absolute `pressure` and
    /// `temperature`. Returns the vapour a kg it leaves with.
    pub fn dry(&mut self, air: Kilograms, ratio: f64, pressure: Pascals, temperature: Kelvin) -> f64 {
        let full = mixing_ratio(saturation(temperature), pressure);
        let capacity = self.capacity;
        self.held.iter_mut().fold(ratio, |r, stage| part(stage, capacity, (air.value(), r), full))
    }

    /// Lets `air` of a reservoir's, carrying `ratio`, back through it to an absolute `pressure`, the atmosphere's, at
    /// `temperature`. Returns the vapour a kg it blows off with.
    pub fn purge(&mut self, air: Kilograms, ratio: f64, pressure: Pascals, temperature: Kelvin) -> f64 {
        let full = mixing_ratio(saturation(temperature), pressure);
        let capacity = self.capacity;
        self.held.iter_mut().rev().fold(ratio, |r, stage| part(stage, capacity, (air.value(), r), full))
    }

    /// The water in its beads.
    #[must_use]
    pub fn held(&self) -> Kilograms {
        Kilograms::new(self.held.iter().sum())
    }

    /// The share of what it can hold that it holds.
    #[must_use]
    pub fn loading(&self) -> f64 {
        self.held.iter().sum::<f64>() / (self.capacity * f64::from(u32::try_from(STAGES).unwrap_or(1)))
    }
}

/// Passes `m` of air carrying `ratio` through a stage that can hold `capacity`, saturated air carrying `full`: the ratio it
/// leaves at is `r_s θ`, `θ` the share the stage holds after, `m (r − r_s θ) = C (θ − θ₀)`.
fn part(stage: &mut f64, capacity: f64, (m, ratio): (f64, f64), full: f64) -> f64 {
    if m <= 0.0 {
        return ratio;
    }
    let after = capacity * kn_math::det::clamp((*stage + m * ratio) / (capacity + m * full), 0.0, 1.0);
    let leaves = ratio - (after - *stage) / m;
    *stage = after;
    kn_math::det::max(leaves, 0.0)
}
