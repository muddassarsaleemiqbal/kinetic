//! A load-sensing priority valve: the steering's oil first, what it does not need to everything else (Danfoss, *OLS priority valves*,
//! technical information; Manring, *Hydraulic Control Systems*, 2005, section 7.5).
//!
//! One spool shares a pump's flow between the steering's port CF and the rest's, EF. Its spring, and the pressure the steering works at,
//! open CF; CF's own pressure opens EF. So it holds the steering's supply its spring's setting above what the steering's load takes: with
//! the wheel still, the steering's signal line drains, CF stands at the setting and the whole flow goes on to EF; turned, the steering unit
//! gets as much as it meters, whatever the loader lifts, and if that is all the pump gives, the loader stops.

use kn_net_core::stamp::at;
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecond, Pascals, SquareMeters};

use super::splits::{drop, land, stamp, unit};
use crate::Fluid;

/// Its spool goes from all of CF to all of EF over this much pressure, Pa (1 bar; this crate's choice).
const BAND: f64 = 1e5;

/// A priority valve. Terminals: the pump, CF (the steering), EF (the rest), the steering's load signal (which passes no flow).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PriorityValve {
    terminals: [Node; 4],
    setting: Pascals,
    area: SquareMeters,
    fluid: Fluid,
    share: f64,
    flows: [f64; 2],
}

impl PriorityValve {
    /// One from `pump` to `steering` first and to `rest` after, its steering's load signal at `signal`: it keeps the steering's supply
    /// `setting` above that signal; either way opens to `area`.
    #[must_use]
    pub fn new([pump, steering, rest, signal]: [Node; 4], setting: Pascals, area: SquareMeters, fluid: Fluid) -> Self {
        let terminals = [pump, steering, rest, signal];
        Self { terminals, setting, area, fluid, share: 0.0, flows: [0.0; 2] }
    }

    /// How far its spool stands toward the rest, 0 (all to the steering) to 1, and the slope in the steering's pressure.
    fn over(&self, v: &[f64]) -> (f64, f64) {
        let (s, d) = unit((drop(v, 1, 3) - self.setting.value()) / BAND);
        (s, d / BAND)
    }

    /// The spool's place at the last commit: 0 with all it has going to the steering, 1 with all going on.
    #[must_use]
    pub const fn spool(&self) -> f64 {
        self.share
    }

    /// The flows to the steering and to the rest at the last commit.
    #[must_use]
    pub fn flows(&self) -> [CubicMetersPerSecond; 2] {
        self.flows.map(CubicMetersPerSecond::new)
    }
}

impl Element<f64> for PriorityValve {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (s, d) = self.over(v);
        let area = self.area.value();
        let (q, g, by) = land(area, 1.0 - s, at(v, 0), at(v, 1), &self.fluid);
        stamp(flows, jac, 4, (0, 1), (q, g), &[(1, -by * d), (3, by * d)]);
        let (q, g, by) = land(area, s, at(v, 0), at(v, 2), &self.fluid);
        stamp(flows, jac, 4, (0, 2), (q, g), &[(1, by * d), (3, -by * d)]);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.share = self.over(v).0;
        let area = self.area.value();
        self.flows = [
            land(area, 1.0 - self.share, at(v, 0), at(v, 1), &self.fluid).0,
            land(area, self.share, at(v, 0), at(v, 2), &self.fluid).0,
        ];
    }
}
