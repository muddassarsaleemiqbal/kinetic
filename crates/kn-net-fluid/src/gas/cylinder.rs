//! A double-acting air cylinder: each chamber's gas is squeezed as the piston moves and air enters ([`Space`]), and the
//! chambers' gauge pressures push the rod, `F = p_A A_A − p_B A_B` (Beater, *Pneumatic Drives*, Springer 2007, §4.1).
//! The rod is a mechanical port on a slider joint, as the hydraulic cylinder's is (`cylinder.rs`): its velocity comes
//! from the multibody solver and its force goes back; its seals' friction is the joint's.

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node, PortKind};
use kn_units::{Kelvin, Kilograms, Meters, Newtons, Pascals, SquareMeters};

use super::air::Gas;
use super::receiver::Walls;
use super::space::Space;

/// A double-acting air cylinder. Terminals: the cap end (extends) and the rod end.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct GasCylinder {
    terminals: [Node; 2],
    areas: [f64; 2],
    stroke: f64,
    dead: f64,
    rate: f64,
    travel: f64,
    /// The travel at the last commit: the step's start.
    start: f64,
    /// Whether `start` and the chambers were set from the first motion.
    primed: bool,
    chambers: [Space; 2],
    pressures: [f64; 2],
}

impl GasCylinder {
    /// A cylinder of `bore`, `rod` diameter and `stroke`, its chambers of `gas` behind `walls` at `around`, each with a
    /// dead volume of 5 % of its swept volume and its port.
    #[must_use]
    pub fn new(
        [cap, rod_end]: [Node; 2],
        [bore, rod, stroke]: [Meters; 3],
        gas: Gas,
        walls: Walls,
        around: Kelvin,
    ) -> Self {
        let disc = |d: Meters| core::f64::consts::FRAC_PI_4 * d.value() * d.value();
        let areas = [disc(bore), disc(bore) - disc(rod)];
        let dead = 0.05 * areas[0] * stroke.value() + 1e-6;
        let chamber = Space::new(dead, gas, walls, around.value());
        let mut cylinder = Self {
            terminals: [cap, rod_end],
            areas,
            stroke: stroke.value(),
            dead,
            rate: 0.0,
            travel: 0.0,
            start: 0.0,
            primed: false,
            chambers: [chamber.clone(), chamber],
            pressures: [0.0; 2],
        };
        cylinder.fit(0.0);
        cylinder
    }

    /// The chambers' volumes at travel `x`, linear in it past the stroke's ends too, as the hydraulic cylinder's are
    /// (`cylinder.rs`), and never under a hundredth of the dead volume.
    fn volumes(&self, x: f64) -> [f64; 2] {
        let floor = 0.01 * self.dead;
        let [cap, ring] = self.areas;
        [kn_math::det::max(self.dead + cap * x, floor), kn_math::det::max(self.dead + ring * (self.stroke - x), floor)]
    }

    /// Fits each chamber's gas to travel `x` at the pressure it is at.
    fn fit(&mut self, x: f64) {
        let volumes = self.volumes(x);
        for (chamber, v) in self.chambers.iter_mut().zip(volumes) {
            chamber.place(v);
        }
    }

    /// The force on the rod at the last commit, extending positive.
    #[must_use]
    pub fn force(&self) -> Newtons {
        let ([a, b], [cap, ring]) = (self.pressures, self.areas);
        Newtons::new(a * cap - b * ring)
    }

    /// The cap end's and rod end's gauge pressures at the last commit.
    #[must_use]
    pub fn pressures(&self) -> [Pascals; 2] {
        self.pressures.map(Pascals::new)
    }

    /// The rod's travel (the multibody solver's).
    #[must_use]
    pub fn travel(&self) -> Meters {
        Meters::new(self.travel)
    }

    /// The piston's area at the cap end and the ring round the rod.
    #[must_use]
    pub fn areas(&self) -> [SquareMeters; 2] {
        self.areas.map(SquareMeters::new)
    }

    /// The gas each chamber holds, cap end first.
    #[must_use]
    pub fn air(&self) -> [Kilograms; 2] {
        let [cap, ring] = &self.chambers;
        [cap.mass(), ring.mass()]
    }

    /// Its chambers' gas temperatures, cap end first.
    #[must_use]
    pub fn temperatures(&self) -> [Option<Kelvin>; 2] {
        let [cap, ring] = &self.chambers;
        [cap, ring].map(|c| Kelvin::new(c.temperature()))
    }
}

impl Element<f64> for GasCylinder {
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
        let dt = ctx.dt.value();
        let volumes = self.volumes(self.start + self.rate * dt);
        for (k, (chamber, volume)) in self.chambers.iter().zip(volumes).enumerate() {
            let (m, by_pressure, _) = chamber.flow(at(v, k), volume, dt);
            shunt(flows, jac, 2, k, m, by_pressure);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let dt = ctx.dt.value();
        let volumes = self.volumes(self.start + self.rate * dt);
        self.pressures = [at(v, 0), at(v, 1)];
        for ((chamber, volume), p) in self.chambers.iter_mut().zip(volumes).zip(self.pressures) {
            chamber.commit(p, volume, dt);
        }
        self.start = self.travel;
    }

    fn port(&self) -> Option<PortKind> {
        Some(PortKind::Linear)
    }

    fn set_motion(&mut self, rate: f64, position: f64) {
        self.rate = rate;
        self.travel = position;
        if !self.primed {
            self.primed = true;
            self.start = position;
            self.fit(position);
        }
    }

    fn motion(&self) -> (f64, f64) {
        (self.rate, self.travel)
    }

    fn effort(&self, _: &Ctx, v: &[f64]) -> f64 {
        let [cap, ring] = self.areas;
        at(v, 0) * cap - at(v, 1) * ring
    }
}
