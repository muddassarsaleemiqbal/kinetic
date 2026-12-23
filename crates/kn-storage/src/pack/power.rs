//! A pack's books over its last step, for the flow view's power balance (`flow-view.md` §3.3; plan 1.19): what its
//! chemistry gave, the heat it made and where else its energy went, each from the term its own step computed.
//!
//! Over a step each cell's chemistry gives `E_oc i` (its equilibrium voltage, Bernardi et al. 1985's `U`, times the
//! current through it, a short's and a bleed's included), and its stored energy falls by that, plus the charge lost to
//! side reactions and self-discharge at `E_oc`, plus its reversible heat `−i T dU/dT` (the reaction's entropy) and its
//! decomposition reactions' heat. That energy leaves as the terminals' `V I`, the cells' heat, their gas, the bleed resistors',
//! the pre-charge resistor's and that of a main fuse that burns on. The books keep each; `kn-couple-machines` meters them against the network's own
//! terminal reading.

use kn_units::{CubicMetersPerSecond, Kelvin};

/// Hydrogen's heat of burning with the water left liquid, J/mol: what splitting that water took in, at its thermoneutral 1.48 V.
const HYDROGEN: f64 = 285.8e3;
/// The gas constant, J/(mol·K), and the air's pressure, Pa.
const R: f64 = 8.314;
const AIR: f64 = 101_325.0;

/// What a pack did over its last step, W; discharge positive.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Power {
    /// Its cells' chemistry, `Σ E_oc,k i_k`: each cell's equilibrium voltage times the current through its chemistry.
    pub chemical: f64,
    /// The charge its cells lost to side reactions (their charge efficiency) and self-discharge, at their equilibrium
    /// voltage, `Σ E_oc,k (i_drained,k − i_k)`. The model does not heat the cells with it.
    pub side: f64,
    /// What the gas its lead-acid cells give off carries away (`lead_acid::Condition`).
    pub gas: f64,
    /// Its cells' heat: Joule, polarisation, hysteresis, reversible, a short's and the decomposition reactions'.
    pub heat: f64,
    /// Of `heat`, the reversible (entropic) part, `−Σ i_k T_k dU/dT`.
    pub reversible: f64,
    /// Of `heat`, the decomposition reactions' (`lithium::runaway`).
    pub reactions: f64,
    /// Its bleed resistors' heat: each bleeding cell's terminal voltage times its bleed current.
    pub bleed: f64,
    /// The pre-charge resistor's heat, `R_pc I²`, while the contactors pre-charge.
    pub precharge: f64,
    /// What a main fuse that burns on gives off.
    #[serde(default)]
    pub arc: f64,
    /// At its terminals, `V I`.
    pub terminal: f64,
}

impl Power {
    /// The rate its stored energy rose: the chemistry's and the side reactions' draw, the reversible heat and the
    /// reactions' heat, taken from it.
    #[must_use]
    pub fn stored(&self) -> f64 {
        -(self.chemical + self.side + self.reversible + self.reactions)
    }

    /// The hydrogen its lead-acid cells give off, measured at `t`: the gas carries its energy as what it would burn for.
    /// 0.42 L for each ampere-hour in each cell, at 0 °C.
    #[must_use]
    pub fn hydrogen(&self, t: Kelvin) -> CubicMetersPerSecond {
        CubicMetersPerSecond::new(self.gas / HYDROGEN * R * t.value() / AIR)
    }
}
