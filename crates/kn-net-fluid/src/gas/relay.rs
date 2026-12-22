//! A self-lapping relay valve: it feeds its delivery from a supply, or exhausts it to the atmosphere, toward a set
//! pressure, and laps (both ways shut) when the delivery reaches it. A diaphragm weighs the delivery's pressure against
//! the set one and lifts the inlet or the exhaust poppet in proportion to their difference, each opening fully past a
//! proportional band: a proportional pressure regulator (Beater, *Pneumatic Drives*, Springer 2007, its chapter on
//! pressure-control valves). Its openings follow the delivery's pressure within the step, so a valve feeding a small
//! volume from a large one holds it without hunting. A driver's brake valve holding a train's brake pipe is one; so is
//! the part of a distributor that fills a brake cylinder.

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecondPascal, KilogramsPerSecond, Pascals};

use super::orifice::Orifice;

/// The band of delivery pressure over which a poppet goes from shut to fully open, Pa (0.05 bar; this crate's
/// choice, half the ±0.1 bar UIC 540 allows a brake cylinder's full pressure).
pub(crate) const BAND: f64 = 5.0e3;

/// The inlet and exhaust of a relay, without its nodes: the law a [`Relay`] and a distributor share.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Lap {
    inlet: Orifice,
    exhaust: Orifice,
    /// The set gauge pressure.
    pub(crate) target: f64,
    /// The share of its ports that is clear, 1 but for ice.
    pub(crate) clear: f64,
}

/// What a lap passes: the flow supply to delivery with its slopes in the supply's and the delivery's pressures, the
/// flow delivery to exhaust with its slopes in the delivery's and the exhaust's, and both flows' slopes in the set
/// pressure.
pub(crate) struct Passed {
    pub(crate) fed: [f64; 3],
    pub(crate) vented: [f64; 3],
    pub(crate) by_target: [f64; 2],
}

impl Lap {
    pub(crate) fn new(inlet: CubicMetersPerSecondPascal, exhaust: CubicMetersPerSecondPascal, critical: f64) -> Self {
        Self { inlet: Orifice::new(inlet, critical), exhaust: Orifice::new(exhaust, critical), target: 0.0, clear: 1.0 }
    }

    /// The share open of the inlet and of the exhaust at delivery pressure `d` and set pressure `target`, and their
    /// slopes in the delivery's.
    fn openings(target: f64, d: f64) -> ((f64, f64), (f64, f64)) {
        let open = |x: f64| {
            if x <= 0.0 {
                (0.0, 0.0)
            } else if x >= BAND {
                (1.0, 0.0)
            } else {
                (x / BAND, 1.0 / BAND)
            }
        };
        let (i, di) = open(target - d);
        let (e, de) = open(d - target);
        ((i, -di), (e, de))
    }

    /// At supply, delivery and exhaust gauge pressures.
    pub(crate) fn pass(&self, s: f64, d: f64, x: f64) -> Passed {
        self.pass_at(self.target, (s, d, x))
    }

    /// The same, held at `target` (a pilot line's) rather than at its own.
    pub(crate) fn pass_at(&self, target: f64, (s, d, x): (f64, f64, f64)) -> Passed {
        let ((i, di), (e, de)) = Self::openings(target, d);
        let c = self.clear;
        let (i, di, e, de) = (c * i, c * di, c * e, c * de);
        let (q, qs, qd) = self.inlet.law(s, d);
        let (w, wd, wx) = self.exhaust.one_way(d, x);
        Passed {
            fed: [i * q, i * qs, i * qd + di * q],
            vented: [e * w, e * wd + de * w, e * wx],
            by_target: [-di * q, -de * w],
        }
    }
}

/// A self-lapping relay valve between a supply, its delivery and the atmosphere.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Relay {
    terminals: [Node; 3],
    lap: Lap,
    fed: f64,
    vented: f64,
}

impl Relay {
    /// Feeding `delivery` from `supply` through an inlet of sonic conductance `inlet`, and exhausting it to the
    /// atmosphere through one of `exhaust`, both of critical pressure ratio `critical`; set to the atmosphere.
    #[must_use]
    pub fn new(
        supply: Node,
        delivery: Node,
        (inlet, exhaust): (CubicMetersPerSecondPascal, CubicMetersPerSecondPascal),
        critical: f64,
    ) -> Self {
        Self {
            terminals: [supply, delivery, Node::REFERENCE],
            lap: Lap::new(inlet, exhaust, critical),
            fed: 0.0,
            vented: 0.0,
        }
    }

    /// Sets the gauge pressure it holds its delivery at.
    pub fn set_target(&mut self, pressure: Pascals) {
        self.lap.target = pressure.value();
    }

    /// Leaves the share `clear` of its ports open, both ways: ice takes the rest, and a valve that is all ice stays as it is.
    pub fn set_clear(&mut self, clear: f64) {
        self.lap.clear = kn_math::det::clamp(clear, 0.0, 1.0);
    }

    /// The mass flow from the supply into the delivery, and from the delivery to the atmosphere, at the last commit.
    #[must_use]
    pub fn flows(&self) -> (KilogramsPerSecond, KilogramsPerSecond) {
        (KilogramsPerSecond::new(self.fed), KilogramsPerSecond::new(self.vented))
    }
}

impl Element<f64> for Relay {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let p = self.lap.pass(at(v, 0), at(v, 1), at(v, 2));
        let [q, qs, qd] = p.fed;
        let [w, wd, wx] = p.vented;
        add(flows, 0, q);
        add(flows, 1, w - q);
        add(flows, 2, -w);
        add(jac, 0, qs);
        add(jac, 1, qd);
        add(jac, 3, -qs);
        add(jac, 4, wd - qd);
        add(jac, 5, wx);
        add(jac, 7, -wd);
        add(jac, 8, -wx);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let p = self.lap.pass(at(v, 0), at(v, 1), at(v, 2));
        (self.fed, self.vented) = (p.fed[0], p.vented[0]);
    }
}
