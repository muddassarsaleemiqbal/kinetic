//! A lead-acid battery: its open-circuit voltage from its state of charge, behind its internal resistance.
//!
//! A lead-acid cell's rest voltage follows its electrolyte's specific gravity, about `SG + 0.84 V` (Linden &
//! Reddy, *Handbook of Batteries*, 3rd ed., section 23.3): from 2.12 V a cell charged (SG 1.28) to 1.94 V
//! discharged (SG 1.10), nearly linear in the charge drawn. The charge is counted in coulombs as the current
//! flows; at zero charge the cell's voltage is its discharged value and the charge stops at zero.

use kn_units::{Amps, Coulombs, Ohms, Volts, Watts};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Branch, Ctx, Element, Node};

/// Rest voltage per cell, charged and discharged.
const CELL_FULL: f64 = 2.12;
const CELL_EMPTY: f64 = 1.94;

/// A lead-acid battery.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Battery {
    terminals: [Node; 2],
    cells: f64,
    internal: Ohms,
    capacity: Coulombs,
    charge: Coulombs,
    current: Amps,
    terminal: Volts,
}

impl Battery {
    /// A battery of `cells` cells (6 for 12 V) with its positive and negative terminals, internal resistance and
    /// capacity, fully charged.
    #[must_use]
    pub fn lead_acid(positive: Node, negative: Node, cells: u8, internal: Ohms, capacity: Coulombs) -> Self {
        Self {
            terminals: [positive, negative],
            cells: f64::from(cells),
            internal,
            capacity,
            charge: capacity,
            current: Amps::ZERO,
            terminal: Volts::ZERO,
        }
    }

    /// The open-circuit voltage now.
    #[must_use]
    pub fn emf(&self) -> Volts {
        let soc = kn_math::det::max(kn_math::det::min(self.charge / self.capacity, 1.0), 0.0);
        Volts::new(self.cells * (CELL_EMPTY + (CELL_FULL - CELL_EMPTY) * soc))
    }

    /// The state of charge, 0 to 1.
    #[must_use]
    pub fn state_of_charge(&self) -> f64 {
        self.charge / self.capacity
    }

    /// The charge left.
    #[must_use]
    pub fn charge(&self) -> Coulombs {
        self.charge
    }

    /// The current it delivers from its positive terminal (negative when charging), at the last commit.
    #[must_use]
    pub fn current(&self) -> Amps {
        self.current
    }

    /// The voltage at its terminals.
    #[must_use]
    pub fn terminal_voltage(&self) -> Volts {
        self.terminal
    }

    /// The power it delivers.
    #[must_use]
    pub fn power(&self) -> Watts {
        self.terminal * self.current
    }
}

impl Element<f64> for Battery {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        // The flow into the battery at its positive terminal: (V − E) / R.
        let g = 1.0 / self.internal.value();
        between(flows, jac, 2, (0, 1), g * (at(v, 0) - at(v, 1) - self.emf().value()), g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.terminal = Volts::new(at(v, 0) - at(v, 1));
        self.current = (self.emf() - self.terminal) / self.internal;
        self.charge = (self.charge - self.current * ctx.dt).clamp(Coulombs::ZERO, self.capacity);
    }
}
