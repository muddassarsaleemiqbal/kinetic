//! A lead-acid battery: its open-circuit voltage from its state of charge, behind its internal resistance.
//!
//! A lead-acid cell's rest voltage follows its electrolyte's specific gravity, about `SG + 0.84 V` (Linden &
//! Reddy, *Handbook of Batteries*, 3rd ed., section 23.3): from 2.12 V a cell charged (SG 1.28) to 1.94 V
//! discharged (SG 1.10), nearly linear in the charge drawn. The charge is counted in coulombs as the current
//! flows; at zero charge the cell's voltage is its discharged value and the charge stops at zero.
//!
//! What a flat battery cannot do is push: as the plates' active mass runs out, the same current polarises what is left of it the
//! more, by the inverse of the charge left (C. M. Shepherd, "Design of Primary and Secondary Cells II", *J. Electrochem. Soc.* 112,
//! 1965, his `K Q / (Q − i t) · i`). A tenth of the charged battery's resistance is taken as that part (an estimate), so it
//! doubles by a tenth of its charge, stands at eleven times by a hundredth, and at none left passes next to nothing. Charging meets
//! the charged battery's resistance alone.

use kn_units::{Amps, Coulombs, Ohms, Volts, Watts};

use kn_net_core::stamp::{at, line, whole};
use kn_net_core::{Branch, Ctx, Element, Line, Node};

/// Rest voltage per cell, charged and discharged.
const CELL_FULL: f64 = 2.12;
const CELL_EMPTY: f64 = 1.94;
/// The share of the charged battery's resistance that is Shepherd's polarisation, and the least charge it is read at.
const POLARISED: f64 = 0.1;
const LEAST: f64 = 1e-6;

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

    /// The same with `share` of its charge left, 0 to 1.
    #[must_use]
    pub fn charged_to(mut self, share: f64) -> Self {
        self.charge = self.capacity * kn_math::det::clamp(share, 0.0, 1.0);
        self
    }

    /// The open-circuit voltage now.
    #[must_use]
    pub fn emf(&self) -> Volts {
        let soc = kn_math::det::max(kn_math::det::min(self.charge / self.capacity, 1.0), 0.0);
        Volts::new(self.cells * (CELL_EMPTY + (CELL_FULL - CELL_EMPTY) * soc))
    }

    /// The resistance it discharges through now.
    #[must_use]
    pub fn resistance(&self) -> Ohms {
        let left = kn_math::det::max(self.state_of_charge(), LEAST);
        self.internal * (1.0 - POLARISED + POLARISED / left)
    }

    /// The conductance it works through over a step: out through [`Battery::resistance`], in through the charged one's. The
    /// last step's end says which, so that within a step the battery is the linear element that the solvers take it for,
    /// and the current it commits is the one they solved with.
    fn conductance(&self) -> f64 {
        1.0 / if self.terminal <= self.emf() { self.resistance() } else { self.internal }.value()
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

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        whole(self, ctx, v, flows, jac);
    }

    fn lines(&self, _: &Ctx, v: &[f64], lines: &mut [Line<f64>; 2]) -> bool {
        // The flow into the battery at its positive terminal: (V − E) / R.
        let (volts, g) = (at(v, 0) - at(v, 1), self.conductance());
        lines[0] = line(g * (volts - self.emf().value()), g);
        true
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let through = self.conductance();
        self.terminal = Volts::new(at(v, 0) - at(v, 1));
        self.current = Amps::new((self.emf() - self.terminal).value() * through);
        self.charge = (self.charge - self.current * ctx.dt).clamp(Coulombs::ZERO, self.capacity);
    }
}
