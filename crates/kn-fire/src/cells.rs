//! Lithium-ion cells in thermal runaway (`damage-wear-impacts.md` §7.1): what a cell's reactions have used up comes out as
//! gas through its vent, burns if anything lights it, and is thick smoke that will if nothing has.
//!
//! - **How much.** Larsson, Andersson, Blomqvist and Mellander (*Scientific Reports* 7, 2017, 10018) burnt seven makes of
//!   cell: 17 to 75 kJ of heat for each watt-hour the cell holds full, much the same at any charge, and 12 to 198 mg of
//!   hydrogen fluoride. [`HEAT`] and [`FLUORIDE`] stand between them.
//! - **How fast.** By the charge: their peaks go from 80 to 240 W/Wh empty to 460 to 610 full. A cell gives its gas off as it
//!   empties, `ṁ = m / τ`, with `τ` from the peak and the heat.
//! - **What lights it.** A flame or spark near, or the cell itself, hot enough to throw glowing dust ([`GLOWS`]).
//! - **What puts it out.** Air without oxygen stops the flame but not the cells: their cathodes bring their own, and they go
//!   on venting. Only cooling keeps the next cell from following.

use kn_units::{Kelvin, Kilograms, Seconds, Watts};

use crate::room::LIMITING_OXYGEN;

/// The heat a cell's gas and burning parts give, J for each watt-hour it holds full.
pub const HEAT: f64 = 47e3;
/// The hydrogen fluoride it gives off, kg for each watt-hour (Larsson et al.: 60 mg, between 12 and 198).
pub const FLUORIDE: f64 = 60e-6;
/// The peak heat release, W for each watt-hour, of an empty cell and of a full one.
const PEAK: [f64; 2] = [150.0, 540.0];
/// The gas's own heat of combustion, J/kg (estimate: a mixture of hydrogen, carbon monoxide, hydrocarbons and carbon dioxide
/// with electrolyte's vapour).
const GAS: f64 = 15e6;
/// The cell temperature that throws dust hot enough to light its gas (estimate).
const GLOWS: f64 = 873.15;

/// What a pack's cells have to vent and are venting.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Venting {
    /// The heat still in the cells that have run away, J.
    held: f64,
    /// What each watt-hour of them releases at its peak, W, weighed by what they held.
    peak: f64,
    /// Whether its gas burns.
    pub burning: bool,
    /// The hydrogen fluoride given off so far.
    pub fluoride: Kilograms,
}

/// What came out over a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vented {
    /// The heat its flame gave.
    pub heat: Watts,
    /// The gas that came out unburnt.
    pub gas: Kilograms,
}

impl Venting {
    /// None.
    pub const EMPTY: Self = Self { held: 0.0, peak: 0.0, burning: false, fluoride: Kilograms::new(0.0) };

    /// Takes in `watt_hours` of cells that have just run away at a charge of `charge`, 0 to 1.
    pub fn take(&mut self, watt_hours: f64, charge: f64) {
        let more = HEAT * watt_hours.max(0.0);
        let [empty, full] = PEAK;
        let peak = empty + (full - empty) * charge.clamp(0.0, 1.0);
        let all = self.held + more;
        if all > 0.0 {
            self.peak = (self.peak * self.held + peak * more) / all;
        }
        self.held = all;
    }

    /// The heat still to come, J.
    #[must_use]
    pub const fn held(&self) -> f64 {
        self.held
    }

    /// One step of `dt`, the hottest cell at `hottest`, a flame or spark near it or not (`pilot`), in air of `oxygen` share.
    pub fn step(&mut self, hottest: Kelvin, pilot: bool, oxygen: f64, dt: Seconds) -> Vented {
        let t = dt.value();
        if self.held <= 1.0 {
            (self.held, self.burning) = (0.0, false);
            return Vented::default();
        }
        if oxygen < LIMITING_OXYGEN {
            self.burning = false;
        } else if pilot || hottest.value() > GLOWS {
            self.burning = true;
        }
        let out = self.held * (1.0 - kn_math::det::exp(-self.peak / HEAT * t));
        self.held -= out;
        self.fluoride += Kilograms::new(FLUORIDE * out / HEAT);
        if self.burning {
            Vented { heat: Watts::new(out / t.max(1e-12)), gas: Kilograms::new(0.0) }
        } else {
            Vented { heat: Watts::new(0.0), gas: Kilograms::new(out / GAS) }
        }
    }
}

#[cfg(test)]
mod tests;
