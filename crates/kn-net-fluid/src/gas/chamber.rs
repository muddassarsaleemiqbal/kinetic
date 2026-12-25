//! An air brake chamber: a diaphragm of effective area `A` pushes a rod against its return spring, first across the
//! linings' running clearance and then against the drum and its S-cam, whose give is a stiff spring (Limpert, *Brake
//! Design and Safety*, 3rd ed., ch. 6; the Bosch *Automotive Handbook*, commercial vehicles' brake systems).
//!
//! The pushrod's mass is grams against kilonewtons, so its stroke is where its forces balance at the chamber's pressure,
//!
//! `p A = F₀ + k_s x + k_b max(x − x_c, 0)`, held to `0 ≤ x ≤ stroke`,
//!
//! and the chamber's volume `V₀ + A x(p)` moves with its pressure within the step ([`Space`]). What it pushes the
//! slack adjuster with, `k_b (x − x_c)`, is what a wheel's brake is given; a lining worn past the chamber's stroke
//! leaves the rod on its stop and the brake with less. No pushrod body is needed in the multibody world.

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{Kelvin, Kilograms, Meters, Newtons, Pascals, SquareMeters};

use super::air::Gas;
use super::receiver::Walls;
use super::space::Space;

/// A brake chamber's size and what it pushes on.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Diaphragm {
    /// Its effective area.
    pub area: SquareMeters,
    /// Its full stroke.
    pub stroke: Meters,
    /// The return spring's force at rest, and what it gains a metre.
    pub spring: (Newtons, f64),
    /// The stroke at which the linings meet the drum: its adjustment.
    pub clearance: Meters,
    /// The drum's, cam's and slack adjuster's stiffness at the pushrod, N/m.
    pub foundation: f64,
}

impl Diaphragm {
    /// A long-stroke type `size` chamber, by its effective area in square inches as SAE J1469 numbers them (24 and 30 are
    /// the steer and drive axles'): 64 mm of stroke, a 300 N return spring of 13 N/mm, adjusted to 25 mm, on a brake
    /// that gives a millimetre for 750 N (typical figures, not one maker's; type 30's 10 kN at 5.7 bar and 39 mm).
    #[must_use]
    pub fn of_type(size: f64) -> Self {
        Self {
            area: SquareMeters::new(size * 0.0254 * 0.0254),
            stroke: Meters::new(0.064),
            spring: (Newtons::new(300.0), 13e3),
            clearance: Meters::new(0.025),
            foundation: 750e3,
        }
    }

    /// The stroke gauge pressure `p` holds, m, and its slope in the pressure.
    fn stroke_at(&self, p: f64) -> (f64, f64) {
        let (a, (preload, rate)) = (self.area.value(), self.spring);
        let force = p * a - preload.value();
        if force <= 0.0 {
            return (0.0, 0.0);
        }
        let free = rate * self.clearance.value();
        let (x, k) = if force <= free {
            (force / rate, rate)
        } else {
            let k = rate + self.foundation;
            (self.clearance.value() + (force - free) / k, k)
        };
        if x >= self.stroke.value() { (self.stroke.value(), 0.0) } else { (x, a / k) }
    }

    /// What it pushes the slack adjuster with at stroke `x`, N.
    pub(super) fn push(&self, x: f64) -> f64 {
        self.foundation * kn_math::det::max(x - self.clearance.value(), 0.0)
    }
}

/// A service brake chamber at a node.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct BrakeChamber {
    terminals: [Node; 1],
    diaphragm: Diaphragm,
    /// Its volume at no stroke, m³.
    dead: f64,
    space: Space,
    pressure: f64,
    stroke: f64,
}

impl BrakeChamber {
    /// A chamber of `diaphragm` at `node`, released, its `gas` behind `walls` at `around`; its volume at no stroke is a
    /// centimetre behind its diaphragm.
    #[must_use]
    pub fn new(node: Node, diaphragm: Diaphragm, gas: Gas, walls: Walls, around: Kelvin) -> Self {
        let dead = 0.01 * diaphragm.area.value();
        let space = Space::new(dead, gas, walls, around.value());
        Self { terminals: [node], diaphragm, dead, space, pressure: 0.0, stroke: 0.0 }
    }

    /// Sets the stroke at which its linings meet the drum, as they wear or are adjusted.
    pub fn set_clearance(&mut self, clearance: Meters) {
        if clearance.value().is_finite() {
            self.diaphragm.clearance = clearance.max(Meters::ZERO);
        }
    }

    /// Its pushrod's stroke at the last commit.
    #[must_use]
    pub fn stroke(&self) -> Meters {
        Meters::new(self.stroke)
    }

    /// The force its pushrod puts on the slack adjuster at the last commit.
    #[must_use]
    pub fn push(&self) -> Newtons {
        Newtons::new(self.diaphragm.push(self.stroke))
    }

    /// The air it holds.
    #[must_use]
    pub fn air(&self) -> Kilograms {
        self.space.mass()
    }

    /// Its gauge pressure at the last commit.
    #[must_use]
    pub fn pressure(&self) -> Pascals {
        Pascals::new(self.pressure)
    }
}

impl Element<f64> for BrakeChamber {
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
        let p = at(v, 0);
        let area = self.diaphragm.area.value();
        let (x, dx) = self.diaphragm.stroke_at(p);
        let (m, by_pressure, by_volume) = self.space.flow(p, self.dead + area * x, ctx.dt.value());
        shunt(flows, jac, 1, 0, m, by_pressure + by_volume * area * dx);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.pressure = at(v, 0);
        self.stroke = self.diaphragm.stroke_at(self.pressure).0;
        let volume = self.dead + self.diaphragm.area.value() * self.stroke;
        self.space.commit(self.pressure, volume, ctx.dt.value());
    }
}
