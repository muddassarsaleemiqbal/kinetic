//! A 4/3 directional control valve, tandem centre, solenoid-operated: ports P (pressure), T (tank), A and B.
//!
//! Its spool's position `s` runs from −1 to 1. Each path is a metering orifice whose area grows with the spool's
//! opening (Merritt, *Hydraulic Control Systems*, section 5.2, the four-way spool valve): P→A and B→T open for
//! `s > 0`, P→B and A→T for `s < 0`, and in the centre P→T is open (tandem centre: the pump unloads, A and B are
//! held). A closed land still leaks through its radial clearance, here 0.1 % of full area. The spool moves toward
//! its solenoids' command at a finite rate (full stroke in 60 ms).

use kn_units::{CubicMetersPerSecond, SquareMeters};

use super::Fluid;
use super::orifice::{VALVE_TRANSITION, orifice_flow};
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// The leak through a closed land, as a fraction of full area.
const LEAK: f64 = 1e-3;
/// Full stroke time, s.
const STROKE: f64 = 0.06;

/// A 4/3 tandem-centre valve. Terminals: P, T, A, B.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct DirectionalValve {
    terminals: [Node; 4],
    area: SquareMeters,
    fluid: Fluid,
    spool: f64,
    /// The solenoids' command: −1, 0 or 1 (B, centre, A).
    pub command: f64,
    flows: [f64; 5],
}

/// Path terminal pairs: P→A, B→T, P→B, A→T, P→T.
const PATHS: [(usize, usize); 5] = [(0, 2), (3, 1), (0, 3), (2, 1), (0, 1)];

impl DirectionalValve {
    /// A valve with `area` fully open per path, centred.
    #[must_use]
    pub fn new(terminals: [Node; 4], area: SquareMeters, fluid: Fluid) -> Self {
        Self { terminals, area, fluid, spool: 0.0, command: 0.0, flows: [0.0; 5] }
    }

    fn openings(&self) -> [f64; 5] {
        let s = self.spool;
        let a = kn_math::det::max(s, 0.0);
        let b = kn_math::det::max(-s, 0.0);
        let centre = 1.0 - s.abs();
        [a, a, b, b, centre].map(|o| self.area.value() * (o + LEAK))
    }

    /// The spool's position, −1 to 1.
    #[must_use]
    pub fn spool(&self) -> f64 {
        self.spool
    }

    /// The flow P→A, B→T, P→B, A→T and P→T.
    #[must_use]
    pub fn path_flows(&self) -> [CubicMetersPerSecond; 5] {
        self.flows.map(CubicMetersPerSecond::new)
    }
}

impl Element<f64> for DirectionalValve {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let rho = self.fluid.density.value();
        for (&(p, q), area) in PATHS.iter().zip(self.openings()) {
            let (f, g) = orifice_flow(area, at(v, p) - at(v, q), rho, VALVE_TRANSITION);
            between(flows, jac, 4, (p, q), f, g);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let rho = self.fluid.density.value();
        for ((&(p, q), area), out) in PATHS.iter().zip(self.openings()).zip(&mut self.flows) {
            *out = orifice_flow(area, at(v, p) - at(v, q), rho, VALVE_TRANSITION).0;
        }
        let target = kn_math::det::max(kn_math::det::min(self.command, 1.0), -1.0);
        let most = ctx.dt.value() / STROKE;
        self.spool += kn_math::det::max(kn_math::det::min(target - self.spool, most), -most);
    }
}
