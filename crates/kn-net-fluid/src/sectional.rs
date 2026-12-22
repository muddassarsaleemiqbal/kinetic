//! A section of an open-centre sectional (bank) valve, as mobile machines use: ports C (the open-centre passage in),
//! N (the open-centre passage out, to the next section or the tank), P (the parallel pressure gallery), T (the tank
//! gallery), A and B.
//!
//! The pump's flow threads every section's open-centre passage, C to N, to the tank, so with every spool centred it
//! circulates at low pressure. A spool moved by `s` (−1 to 1) closes its section's passage by `|s|`, so the pump's
//! pressure rises until the gallery drives the actuator: P→A and B→T open by `s > 0`, P→B and A→T by `s < 0`
//! (Merritt, *Hydraulic Control Systems*, section 5.2, for each path as a metering orifice; Parker, *Mobile
//! Hydraulic Valves*, the open-centre parallel circuit). Its spool is a motor spool: in the centre A and B open to
//! the tank gallery, so no pressure is trapped in its lines, as a counterbalance valve on them needs (Sun Hydraulics,
//! *Counterbalance Valves*, technical tips: "the directional valve should have its A and B ports open to tank in
//! neutral"). A closed land leaks through its radial clearance, 0.1 % of full area. The spool moves toward its
//! command at a finite rate (full stroke in 60 ms).
//!
//! The open-centre passage is its own bore, cored larger than the work ports: with every spool centred the pump's
//! whole flow threads it through each section in turn, so a bank's neutral drop is a few bar, not a work port's
//! metering drop a section (core stress gate, round 9: scene A's sections, their passage sized as their work ports,
//! idled the pumps at about 117 bar centred).
//!
//! The tank gallery is not the open-centre passage. A stack whose sections passed their return into the next one's
//! pressure port vented each motor spool into the oil driving the sections downstream (core stress gate, round 8).

use kn_units::{CubicMetersPerSecond, SquareMeters};

use super::Fluid;
use super::orifice::{VALVE_TRANSITION, orifice_flow};
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// The leak through a closed land, as a fraction of full area.
const LEAK: f64 = 1e-3;
/// Full stroke time, s.
const STROKE: f64 = 0.06;

/// A proportional spool's vents: the share of its travel they close over, and their area as a share of its work paths'
/// (notches; this crate's choice).
const NOTCH: [f64; 2] = [0.03, 0.1];
/// The least share of its flow its driver answers.
const STILL: f64 = 2e-3;
/// Path terminal pairs: C→N, P→A, B→T, P→B, A→T.
const PATHS: [(usize, usize); 5] = [(0, 1), (2, 4), (5, 3), (2, 5), (4, 3)];

/// One section of an open-centre bank valve with a motor spool. Terminals: C, N, P, T, A, B.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SectionalValve {
    terminals: [Node; 6],
    area: SquareMeters,
    /// The open-centre passage's area fully open.
    centre: SquareMeters,
    fluid: Fluid,
    /// The travel its vents close over, and their area fully open as a share of the work paths'.
    vent: [f64; 2],
    spool: f64,
    /// The solenoids' command, −1 to 1: B, centre, A.
    pub command: f64,
    flows: [f64; 5],
}

impl SectionalValve {
    /// A section whose work paths open to `area` and whose open-centre passage to `centre`, centred.
    #[must_use]
    pub fn new(terminals: [Node; 6], area: SquareMeters, centre: SquareMeters, fluid: Fluid) -> Self {
        Self { terminals, area, centre, fluid, vent: [1.0, 1.0], spool: 0.0, command: 0.0, flows: [0.0; 5] }
    }

    /// The section with a proportional spool: its vents are notches that close over the first [`NOTCH`] of its travel,
    /// so a part-open spool meters all it lets through to its actuator, where the switching spool above vents its
    /// pressure side's far line until it is nearly through its stroke.
    #[must_use]
    pub const fn proportional(self) -> Self {
        Self { vent: NOTCH, ..self }
    }

    /// The command that opens a [`proportional`](Self::proportional) section's work paths to `share` of full, −1 to 1: past
    /// its notches' travel, over which its vents would let the line's oil back to the tank, as a proportional valve's driver
    /// steps its current over the spool's dead band.
    #[must_use]
    pub fn command_for(share: f64) -> f64 {
        let [travel, _] = NOTCH;
        let s = share.abs();
        if s > STILL { share.signum() * kn_math::det::max(s, travel) } else { 0.0 }
    }

    /// The open-centre passage's area that passes `flow` centred at a drop of `drop`, by the orifice law, which reads
    /// the drop's size alone (`Q = Cd A √(2 |Δp| / ρ)`; Merritt, *Hydraulic Control Systems*, 1967, section 3.2).
    #[must_use]
    pub fn centre_for(flow: CubicMetersPerSecond, drop: kn_units::Pascals, fluid: Fluid) -> SquareMeters {
        let speed = libm::sqrt(2.0 * libm::fabs(drop.value()) / fluid.density.value());
        SquareMeters::new(flow.value() / (super::orifice::CD * kn_math::det::max(speed, f64::MIN_POSITIVE)))
    }

    /// Each path's opening: C→N, P→A, B→T, P→B, A→T. The motor spool's A→T and B→T open toward the centre as its
    /// open-centre passage does, or over its notches' travel.
    fn openings(&self) -> [f64; 5] {
        let s = self.spool;
        let a = kn_math::det::max(s, 0.0);
        let b = kn_math::det::max(-s, 0.0);
        let centre = 1.0 - s.abs();
        let work = self.area.value();
        let [travel, share] = self.vent;
        let vent = share * kn_math::det::max(1.0 - s.abs() / travel, 0.0);
        [
            self.centre.value() * (centre + LEAK),
            work * (a + LEAK),
            work * (a + vent + LEAK),
            work * (b + LEAK),
            work * (b + vent + LEAK),
        ]
    }

    /// The spool's position, −1 to 1.
    #[must_use]
    pub fn spool(&self) -> f64 {
        self.spool
    }

    /// The flow C→N, P→A, B→T, P→B and A→T at the last commit.
    #[must_use]
    pub fn path_flows(&self) -> [CubicMetersPerSecond; 5] {
        self.flows.map(CubicMetersPerSecond::new)
    }
}

impl Element<f64> for SectionalValve {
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
            between(flows, jac, 6, (p, q), f, g);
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
