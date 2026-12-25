//! The piston of a brake whose discs run in oil (Merritt, *Hydraulic Control Systems*, 1967, chapter 6, for a piston on springs; Budynas and
//! Nisbett, *Shigley's Mechanical Engineering Design*, 10th ed., section 16-5, for the discs).
//!
//! - **Oil on** ([`DiscPiston::pressed`]), a service brake: springs hold the piston back. The pressure that beats them takes it through the
//!   discs' running clearance, and only what is over that clamps them.
//! - **Springs on** ([`DiscPiston::sprung`]), a parking brake: the springs clamp the discs, and the oil that holds them back lets the machine
//!   go. With no pressure left it is on by itself.
//!
//! What it swallows matters as much as what it presses: each press of the pedal takes the clearance's oil out of the accumulators, and more as
//! the discs wear, so the pistons decide how many stops are left when the engine has died.

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMeters, Meters, Newtons, NewtonsPerMeter, Pascals, SquareMeters};

use super::splits::unit;

/// How much the springs' force grows as the piston goes through the clearance, as a share of it: soft springs, long pressed.
const SOFT: f64 = 0.08;

/// What a brake's piston is.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DiscPistonSpec {
    /// Its area, all the pistons on its line together.
    pub area: SquareMeters,
    /// Its springs' force.
    pub springs: Newtons,
    /// The discs' running clearance, all their gaps together.
    pub clearance: Meters,
    /// How stiff the pressed pack and its housing are.
    pub stiffness: NewtonsPerMeter,
}

/// A piston on a pack of discs. Terminal: its oil.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct DiscPiston {
    terminals: [Node; 1],
    spec: DiscPistonSpec,
    sprung: bool,
    worn: f64,
    held: f64,
    pressure: f64,
}

impl DiscPiston {
    /// One whose oil presses the discs together.
    #[must_use]
    pub const fn pressed(node: Node, spec: DiscPistonSpec) -> Self {
        Self { terminals: [node], spec, sprung: false, worn: 0.0, held: 0.0, pressure: 0.0 }
    }

    /// One whose springs do, against its oil.
    #[must_use]
    pub const fn sprung(node: Node, spec: DiscPistonSpec) -> Self {
        Self { sprung: true, ..Self::pressed(node, spec) }
    }

    /// Wears its discs by `depth` in all, so that the piston goes that much farther before they touch.
    pub fn wear(&mut self, depth: Meters) {
        self.worn += depth.value().max(0.0);
    }

    /// The pressure that beats its springs.
    #[must_use]
    pub fn beats(&self) -> Pascals {
        Pascals::new(self.spec.springs.value() / self.spec.area.value())
    }

    /// How hard the discs are pressed together.
    #[must_use]
    pub fn clamp(&self) -> Newtons {
        let force = self.pressure * self.spec.area.value();
        let springs = self.spec.springs.value();
        Newtons::new(if self.sprung { springs - force.max(0.0) } else { force - springs * (1.0 + SOFT) }.max(0.0))
    }

    /// The oil that it holds.
    #[must_use]
    pub const fn contents(&self) -> CubicMeters {
        CubicMeters::new(self.held)
    }

    /// The oil that it holds at `p`, and the slope in it.
    fn oil(&self, p: f64) -> (f64, f64) {
        let DiscPistonSpec { area, springs, clearance, stiffness } = self.spec;
        let (area, k) = (area.value(), stiffness.value());
        let beats = springs.value() / area;
        let gap = clearance.value() + self.worn;
        // Through the clearance on its springs, and the pack's own give on the side of it where the discs touch.
        let (way, slope) = unit((p - beats) / (SOFT * beats));
        let (under, over) = (p.clamp(0.0, beats), (p - beats * (1.0 + SOFT)).max(0.0));
        let (squeezed, gives) = if self.sprung { (under, p > 0.0 && p < beats) } else { (over, over > 0.0) };
        let give = area * area / k;
        (area * gap * way + give * squeezed, area * gap * slope / (SOFT * beats) + if gives { give } else { 0.0 })
    }
}

impl Element<f64> for DiscPiston {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn stores(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (now, slope) = self.oil(at(v, 0));
        let dt = ctx.dt.value();
        shunt(flows, jac, 1, 0, (now - self.held) / dt, slope / dt);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.pressure = at(v, 0);
        self.held = self.oil(self.pressure).0;
    }
}
