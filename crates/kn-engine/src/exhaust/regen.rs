//! Burning a particulate filter clean on purpose (`machines-engines.md` §4): its controller reads the filter's drop,
//! knows from it how much it holds, and past a limit has the engine inject fuel late in the stroke, too late to push, which
//! burns in the oxidation catalyst ahead of the filter and brings it to 620 °C, where its soot burns.
//!
//! ```text
//! ṁ_late = ṁ c_p (T_aim − T_in) / (η_DOC LHV),    no more than the oxygen left burns: ṁ Y_O₂ / 3.4
//! ```
//!
//! It needs its catalyst lit. A machine that never works hard enough or long enough for that fills its filter until it chokes,
//! which is what short trips do to one. What the oil leaves is ash, which does not burn; the controller takes the drop it
//! makes for soot and cleans the oftener for it, until the filter is taken out and washed.

use super::after::{Aftertreatment, Treated};
use super::formation::Emissions;
use crate::gas::CP_EXHAUST;

/// Diesel's heat, J/kg, and the oxygen a kilogram of it burns, kg.
const LHV: f64 = 42.6e6;
const OXYGEN: f64 = 3.4;
/// How lit its catalyst must be, the share of fuel it burns.
const LIT: f64 = 0.8;
/// The least share of its filter's rated flow at which its drop says anything.
const READS: f64 = 0.1;

/// The controller that keeps a filter clean.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Regenerator {
    /// The soot it starts at and the soot it stops at, kg/m³ of filter (g/L).
    pub band: [f64; 2],
    /// The heat it brings the filter to, K.
    pub aim: f64,
    /// Whether it is burning the filter clean.
    burning: bool,
    /// What it reads the filter to hold, kg/m³.
    reads: f64,
}

impl Default for Regenerator {
    /// From 6 g/L down to 1, at 620 °C.
    fn default() -> Self {
        Self { band: [6.0, 1.0], aim: 893.15, burning: false, reads: 0.0 }
    }
}

impl Regenerator {
    /// Whether it is burning the filter clean: the lamp that asks a driver not to stop.
    #[must_use]
    pub const fn is_burning(&self) -> bool {
        self.burning
    }

    /// What it reads the filter to hold, kg/m³: soot and ash alike.
    #[must_use]
    pub const fn reads(&self) -> f64 {
        self.reads
    }

    /// Steps the line over `dt` behind an engine giving `e`, the outlet at `p` (Pa) and the DEF at `t_def` (K), with what it
    /// has the engine inject late; returns that, kg/s.
    pub fn step(
        &mut self,
        line: &Aftertreatment,
        s: &mut Treated,
        e: &Emissions,
        (p, t_def): (f64, f64),
        dt: f64,
    ) -> f64 {
        if let Some(held) = line.reads(s, READS) {
            self.reads = held;
        }
        let [full, clean] = self.band;
        self.burning = !s.broken && self.reads > if self.burning { clean } else { full };
        let burns = line.lit(s);
        let late = if self.burning && burns > LIT {
            let asked = e.flow * CP_EXHAUST * (self.aim - e.temperature) / (burns * LHV) - e.unburnt;
            asked.clamp(0.0, (e.flow * e.oxygen / OXYGEN).max(0.0))
        } else {
            0.0
        };
        let left = (e.oxygen - late * burns * OXYGEN / e.flow.max(1e-9)).max(0.0);
        line.step(s, &Emissions { unburnt: e.unburnt + late, oxygen: left, ..*e }, p, t_def, dt);
        late
    }
}
