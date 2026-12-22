//! A joystick's pilot stage: the pressure-reducing valves under its plate and the end caps of the spool they move (Bosch Rexroth, *Pilot
//! control devices 4TH6*, RE 64551; Merritt, *Hydraulic Control Systems*, 1967, section 5.6 for the reducer).
//!
//! - **The reducer** ([`Reducer`]) holds its outlet at its setting from a supply that stands higher: its spool opens the supply to an
//!   outlet below it and the drain to one above it, so it lets a line down as well as filling it.
//! - **The joystick** ([`Joystick`]) presses each reducer's spring by how far it is tipped: nothing over its first play, then a step to the
//!   pressure at which a spool starts, then in proportion to the end of its travel.
//! - **The end caps** ([`SpoolCaps`]) turn two pilot pressures into a main spool's place: a spring holds it centred until they differ by
//!   the start pressure, and lets it go to its end at the end pressure. The spool sweeps oil in one cap and out of the other as it goes, so
//!   long thin pilot lines, or cold oil in them, make a machine answer late.

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMeters, CubicMetersPerSecond, Pascals, SquareMeters};

use super::splits::{land, stamp, unit};
use crate::Fluid;

/// A reducer's spool goes from shut to open, either way, over this much pressure, Pa (0.5 bar; this crate's choice).
const BAND: f64 = 5e4;

/// A pressure-reducing and relieving valve. Terminals: supply, outlet, drain.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Reducer {
    terminals: [Node; 3],
    area: SquareMeters,
    fluid: Fluid,
    setting: f64,
    flows: [f64; 2],
}

impl Reducer {
    /// One from `supply` to `outlet`, letting it down to `drain`, set to nothing; either land opens to `area`.
    #[must_use]
    pub fn new([supply, outlet, drain]: [Node; 3], area: SquareMeters, fluid: Fluid) -> Self {
        Self { terminals: [supply, outlet, drain], area, fluid, setting: 0.0, flows: [0.0; 2] }
    }

    /// The same, set to `setting`.
    #[must_use]
    pub const fn at(self, setting: Pascals) -> Self {
        Self { setting: setting.value(), ..self }
    }

    /// Sets the pressure its spring asks for.
    pub const fn set(&mut self, setting: Pascals) {
        self.setting = setting.value();
    }

    /// The pressure its spring asks for.
    #[must_use]
    pub const fn setting(&self) -> Pascals {
        Pascals::new(self.setting)
    }

    /// Its lands' openings, supply to outlet and outlet to drain, each with its slope in the outlet's pressure.
    fn lands(&self, v: &[f64]) -> [(f64, f64); 2] {
        let over = (at(v, 1) - self.setting) / BAND;
        let ((fill, df), (vent, dv)) = (unit(-over), unit(over));
        [(fill, -df / BAND), (vent, dv / BAND)]
    }

    /// The flows from its supply and to its drain at the last commit.
    #[must_use]
    pub fn flows(&self) -> [CubicMetersPerSecond; 2] {
        self.flows.map(CubicMetersPerSecond::new)
    }
}

impl Element<f64> for Reducer {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        for ((open, slope), (p, q)) in self.lands(v).into_iter().zip([(0, 1), (1, 2)]) {
            let (flow, g, by) = land(self.area.value(), open, at(v, p), at(v, q), &self.fluid);
            stamp(flows, jac, 3, (p, q), (flow, g), &[(1, by * slope)]);
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        for (((open, _), (p, q)), out) in self.lands(v).into_iter().zip([(0, 1), (1, 2)]).zip(&mut self.flows) {
            *out = land(self.area.value(), open, at(v, p), at(v, q), &self.fluid).0;
        }
    }
}

/// What a joystick's plate asks of the reducers under it as it tips.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Joystick {
    /// The share of its travel over which it asks for nothing.
    pub play: f64,
    /// The pressure it steps to past its play.
    pub start: Pascals,
    /// The pressure at the end of its travel.
    pub end: Pascals,
}

impl Joystick {
    /// An excavator's or a loader's: 5.8 to 19 bar past a tenth of its travel (Rexroth 4TH6, control curve 06; the play is an
    /// estimate).
    pub const MACHINE: Self = Self { play: 0.1, start: Pascals::new(5.8e5), end: Pascals::new(19e5) };

    /// The pressures it asks of the two reducers of an axis tipped to `lever`, −1 to 1: the one it is tipped toward first.
    #[must_use]
    pub fn asks(&self, lever: f64) -> [Pascals; 2] {
        let s = kn_math::det::min(lever.abs(), 1.0);
        if s <= self.play {
            return [Pascals::ZERO; 2];
        }
        let p = self.start + (self.end - self.start) * ((s - self.play) / (1.0 - self.play));
        if lever > 0.0 { [p, Pascals::ZERO] } else { [Pascals::ZERO, p] }
    }
}

/// The two end caps of a pilot-operated spool, with its centring spring. Terminals: the pilot lines A and B.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SpoolCaps {
    terminals: [Node; 2],
    /// What each cap takes in over the spool's whole travel to one side, m³.
    swept: f64,
    start: f64,
    end: f64,
    before: f64,
}

impl SpoolCaps {
    /// Caps that sweep `swept` from the centre to either end, on a spool that leaves its centre at a difference of `start` and is at
    /// its end at `end`.
    #[must_use]
    pub fn new([a, b]: [Node; 2], swept: CubicMeters, start: Pascals, end: Pascals) -> Self {
        Self { terminals: [a, b], swept: swept.value(), start: start.value(), end: end.value(), before: 0.0 }
    }

    /// Where the spool stands with `a` and `b` in its caps, −1 to 1, and the slope in their difference.
    fn place(&self, v: &[f64]) -> (f64, f64) {
        let d = at(v, 0) - at(v, 1);
        let room = self.end - self.start;
        let (s, slope) = unit((d.abs() - self.start) / room);
        (if d < 0.0 { -s } else { s }, slope / room)
    }

    /// The main spool's place, −1 to 1, positive toward A.
    #[must_use]
    pub const fn spool(&self) -> f64 {
        self.before
    }
}

impl Element<f64> for SpoolCaps {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (s, slope) = self.place(v);
        let by = self.swept / ctx.dt.value();
        let (q, g) = (by * (s - self.before), by * slope);
        // What goes into one cap comes out of the other.
        for (k, sign) in [(0, 1.0), (1, -1.0)] {
            add(flows, k, sign * q);
            add(jac, 2 * k, sign * g);
            add(jac, 2 * k + 1, -sign * g);
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.before = self.place(v).0;
    }
}
