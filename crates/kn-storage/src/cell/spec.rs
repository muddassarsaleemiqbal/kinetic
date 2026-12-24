//! What a kind of cell is: its capacity, open-circuit voltage, two-RC impedance and how they move with temperature.

use kn_units::{Coulombs, Ohms, Seconds, Volts};

use super::ocv::{Ocv, T_REF, fitted};
use crate::lead_acid::Kibam;

/// The parameters one kind of cell shares (Plett, *Battery Management Systems*, vol. 1, 2015, ch. 2): its open-circuit
/// voltage, the series resistance `R_0` and the two RC pairs at 25 °C, their Arrhenius rise in the cold, the one-state
/// hysteresis, the charge efficiency and the self-discharge.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CellSpec {
    /// Its chemistry.
    pub chemistry: super::Chemistry,
    /// The capacity at its rated rate and 25 °C.
    pub capacity: Coulombs,
    /// The open-circuit voltage.
    pub ocv: Ocv,
    /// The series resistance `R_0` at 25 °C.
    pub r0: Ohms,
    /// The fast RC pair (charge transfer and double layer): its resistance and time constant at 25 °C.
    pub r1: Ohms,
    /// The fast pair's time constant.
    pub tau1: Seconds,
    /// The slow RC pair (diffusion): its resistance and time constant at 25 °C.
    pub r2: Ohms,
    /// The slow pair's time constant.
    pub tau2: Seconds,
    /// `E_a / R_u` of the resistances, K: `R(T) = R_25 exp(E_a/R_u (1/T − 1/298.15))` (Linden & Reddy, *Handbook of
    /// Batteries*, 3rd ed., §23.4; Plett vol. 1 §2.9). Each pair's capacitance is held, so its time constant rises
    /// with its resistance.
    pub activation: f64,
    /// The hysteresis voltage `M`: the open-circuit voltage after charge sits `M` above that after discharge.
    pub hysteresis: Volts,
    /// The hysteresis rate `κ`: `dh/dt = −|κ I / Q| (h + sign I)` (Plett vol. 1 §2.7).
    pub hysteresis_rate: f64,
    /// The share of charge put in that is stored (1 on discharge).
    pub charge_efficiency: f64,
    /// The fraction of its charge it loses a second at rest, 25 °C; it doubles every 10 K.
    pub self_discharge: f64,
    /// The voltages below and above which the cell is out of its safe window.
    pub window: (Volts, Volts),
    /// The two-well charge model of a lead-acid cell, if it has one (`lead_acid`); otherwise its charge is counted.
    pub wells: Option<Kibam>,
}

/// The impedance at one temperature: `(R_0, R_1, τ_1, R_2, τ_2)`, Ω and s.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Impedance {
    /// `R_0`.
    pub r0: f64,
    /// `R_1`.
    pub r1: f64,
    /// `τ_1`.
    pub tau1: f64,
    /// `R_2`.
    pub r2: f64,
    /// `τ_2`.
    pub tau2: f64,
}

impl CellSpec {
    /// Its impedance at temperature `t` (K, held inside [`super::FITTED`]), each resistance times `scale` (a cell's own spread and its ageing).
    #[must_use]
    pub fn impedance(&self, t: f64, scale: f64) -> Impedance {
        self.slowed(self.slowing(t), scale)
    }

    /// How many times its impedance at 25 °C its impedance is at `t` K (Arrhenius).
    pub(crate) fn slowing(&self, t: f64) -> f64 {
        kn_math::det::exp(self.activation * (1.0 / fitted(t) - 1.0 / T_REF))
    }

    /// Its impedance `a` times its own at 25 °C, each resistance times `scale`.
    pub(crate) fn slowed(&self, a: f64, scale: f64) -> Impedance {
        Impedance {
            r0: self.r0.value() * a * scale,
            r1: self.r1.value() * a * scale,
            tau1: self.tau1.value() * a * scale,
            r2: self.r2.value() * a * scale,
            tau2: self.tau2.value() * a * scale,
        }
    }
}
