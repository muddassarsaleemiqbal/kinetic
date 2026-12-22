//! Liquid and air filters loading with dirt until they restrict the flow or open their bypass
//! (`damage-wear-wear-faults.md` §2.6).
//!
//! ISO 16889 (liquids) and ISO 5011 (air) rate an element by its multipass ratio β_x, capturing η = 1 − 1/β of the
//! particles at its rating, and by the dirt it holds before its terminal pressure drop. The clean drop is Darcy flow
//! through the medium, proportional to flow and viscosity; the cake multiplies it by 1 + k (m/M)^3.5, flat for the
//! first two thirds of the capacity and then steep, with k set so the drop reaches the terminal value at capacity.
//! Where a bypass valve is fitted the drop cannot pass its cracking pressure: the element takes the share of the flow
//! that drop drives through it, and the rest goes round it unfiltered.

use kn_math::det;
use kn_units::{CubicMetersPerSecond, Kilograms, KilogramsPerCubicMeter, PascalSeconds, Pascals, Seconds};

/// The cake curve's exponent.
const CAKE: f64 = 3.5;

/// A filter element in its housing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Filter {
    /// The multipass ratio β at the element's rating.
    pub beta: f64,
    /// The dirt it holds at its terminal pressure drop.
    pub capacity: Kilograms,
    /// The clean drop at the rated flow and viscosity.
    pub clean: Pascals,
    /// The terminal drop, at capacity.
    pub terminal: Pascals,
    /// The rated flow.
    pub flow: CubicMetersPerSecond,
    /// The rated viscosity.
    pub viscosity: PascalSeconds,
    /// The bypass valve's cracking pressure, if one is fitted.
    pub bypass: Option<Pascals>,
    /// The dirt held, in kilograms.
    dirt: f64,
}

/// What a step of flow through a filter did.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pass {
    /// The pressure drop across the housing.
    pub drop: Pascals,
    /// The contaminant concentration leaving it.
    pub outlet: KilogramsPerCubicMeter,
    /// The share of the flow that went round the element.
    pub bypassed: f64,
}

impl Filter {
    /// A clean element rated by its β, capacity, clean and terminal drops at a rated flow and viscosity.
    #[must_use]
    pub const fn new(
        beta: f64,
        capacity: Kilograms,
        (clean, terminal): (Pascals, Pascals),
        (flow, viscosity): (CubicMetersPerSecond, PascalSeconds),
        bypass: Option<Pascals>,
    ) -> Self {
        Self { beta, capacity, clean, terminal, flow, viscosity, bypass, dirt: 0.0 }
    }

    /// Fits a new element of the same kind: a service insert swapped.
    pub fn renew(&mut self) {
        self.dirt = 0.0;
    }

    /// The share of contaminant the element captures, 1 − 1/β.
    #[must_use]
    pub fn efficiency(&self) -> f64 {
        1.0 - 1.0 / self.beta.max(1.0)
    }

    /// How open it still is: the share of its clean flow that it passes at the same drop.
    #[must_use]
    pub fn open(&self) -> f64 {
        self.clean.value() / self.element_drop(self.flow, self.viscosity).value().max(1e-9)
    }

    /// Takes its share out of `brought`, the dirt in the oil that went through its element (in a network that knows what went round it),
    /// and says how much that was.
    pub fn trap(&mut self, brought: Kilograms) -> Kilograms {
        let kept = self.efficiency() * brought.value().max(0.0);
        self.dirt += kept;
        Kilograms::new(kept)
    }

    /// The dirt held.
    #[must_use]
    pub const fn dirt(&self) -> Kilograms {
        Kilograms::new(self.dirt)
    }

    /// The element's own drop at this flow and viscosity, with no bypass.
    #[must_use]
    pub fn element_drop(&self, flow: CubicMetersPerSecond, viscosity: PascalSeconds) -> Pascals {
        let cake = self.terminal.value() / self.clean.value().max(1e-9) - 1.0;
        let load = det::pow((self.dirt / self.capacity.value().max(1e-12)).max(0.0), CAKE);
        let darcy =
            (flow.value() / self.flow.value().max(1e-12)) * (viscosity.value() / self.viscosity.value().max(1e-12));
        Pascals::new(self.clean.value() * darcy.abs() * (1.0 + cake * load))
    }

    /// Passes `flow` carrying `inlet` for `step`: the element captures its share of what goes through it.
    pub fn pass(
        &mut self,
        flow: CubicMetersPerSecond,
        viscosity: PascalSeconds,
        inlet: KilogramsPerCubicMeter,
        step: Seconds,
    ) -> Pass {
        let full = self.element_drop(flow, viscosity).value();
        let (drop, through) = match self.bypass {
            Some(cracking) if full > cracking.value() => (cracking.value(), cracking.value() / full),
            _ => (full, 1.0),
        };
        let captured = self.efficiency() * through;
        self.dirt += captured * inlet.value().max(0.0) * flow.value().abs() * step.value().max(0.0);
        Pass {
            drop: Pascals::new(drop),
            outlet: KilogramsPerCubicMeter::new(inlet.value() * (1.0 - captured)),
            bypassed: 1.0 - through,
        }
    }
}
