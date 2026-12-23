//! The hot spot at a nail or a crush. A short through a cell puts its heat, kilowatts of it, into the few grams about it, which
//! light in under a second however well the cell's neighbours and its plate cool the rest; from there the fire goes through the
//! cell as a front. A cell lumped at one temperature knows neither: a 50 Ah one between good conductors stayed at 90 °C on a nail.
//!
//! The spot is a ball of a hundredth of the cell, giving its heat to the rest through what a ball in the wound layers gives,
//! `4 π k r`. It lights at [`LIGHTS`]. The front then takes the cell's reactants at an even rate for as long as it needs from the
//! middle to the ends of a cell as large: nails driven through round cells sent one along them at 10 to 20 mm/s (a study at the
//! Hong Kong Polytechnic University, "Intra-cell thermal runaway propagation within a cylindrical battery induced by nail
//! penetration"). It runs only where what it burns can heat the next layer to where it lights, so that it dies in a cell nearly
//! drained and never starts in an iron phosphate or a titanate one.

use core::f64::consts::PI;

use crate::lithium::Reaction;

/// The spot's share of its cell (an estimate, as are the others below).
const SHARE: f64 = 0.01;
/// What a wound or stacked cell's layers conduct, as one figure for all ways: 25 W/(m·K) along them twice and 1 across.
const CONDUCTS: f64 = 8.5;
/// What a cubic metre of cell holds a kelvin, J.
const HOLDS: f64 = 2.3e6;
/// Where the spot lights, K: Hatchard's anode and cathode use up a fifth of themselves a second there.
const LIGHTS: f64 = 500.0;
/// How far over its cell it gets, K: past the 933 K at which the aluminium of its foils melts, they run away from the short.
const MELTS: f64 = 650.0;
/// How far the front must be able to heat what it burns, K.
const NEEDS: f64 = 300.0;
/// The front's speed, m/s, and how much longer than it is wide the way it goes is.
const SPEED: f64 = 0.012;
const LONG: f64 = 2.0;

/// A cell's hot spot.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Spot {
    /// How far over its cell it stands, K.
    pub over: f64,
    /// How much of the cell the front has still to go through, once it has lit.
    pub left: Option<f64>,
}

impl Spot {
    /// The spot over a step of `dt` s with `heat` W put in it, in a cell at `t` K that holds `holds` J/K: the heat it takes up and
    /// does not pass on, W.
    pub fn step(&mut self, heat: f64, holds: f64, dt: f64) -> f64 {
        if heat <= 0.0 && self.over <= 1e-6 {
            self.over = 0.0;
            return 0.0;
        }
        let own = SHARE * holds;
        let passes = 4.0 * PI * CONDUCTS * kn_math::det::pow(0.75 / PI * own / HOLDS, 1.0 / 3.0);
        let was = self.over;
        let to = heat / passes;
        self.over = (to + (was - to) * kn_math::det::exp(-passes * dt / own)).min(MELTS);
        own * (self.over - was) / dt
    }

    /// The share of what is left of the cell's reactants that a front takes over the step, in a cell of `amp_hours` at `t` K charged
    /// to `charge`.
    pub fn burns(
        &mut self,
        reactions: &[Reaction; 3],
        (amp_hours, charge): (f64, f64),
        (t, holds): (f64, f64),
        dt: f64,
    ) -> f64 {
        let whole: f64 = reactions.iter().map(|r| r.heat).sum();
        let goes = whole * amp_hours * charge / holds > NEEDS;
        if self.left.is_none() && goes && t + self.over > LIGHTS {
            self.left = Some(1.0);
        }
        let Some(left) = self.left.filter(|l| *l > 0.0) else { return 0.0 };
        let way = 0.5 * LONG * kn_math::det::pow(holds / HOLDS / LONG, 1.0 / 3.0);
        let now = (left - SPEED * dt / way).max(0.0);
        self.left = Some(now);
        1.0 - now / left
    }
}
