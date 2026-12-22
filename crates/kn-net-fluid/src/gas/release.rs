//! The valves that make a long vehicle's brakes quick, and a check valve.
//!
//! - **A piloted relay** ([`PilotRelay`]): a [`super::Relay`] whose set pressure is a line's, so the foot valve fills
//!   only the pilot line and the brakes fill from the reservoir beside them (Bendix's R-12 and WABCO's 973 001 are such).
//! - **A quick-release valve** ([`QuickRelease`]): a diaphragm that lets its supply through to the brakes and, when the
//!   supply falls below them, seats on it and opens them to the atmosphere where they are, so the air need not go back
//!   through the foot valve (Bendix's QR-1).
//! - **A check valve** ([`GasCheck`]): one way, as holds a reservoir's air when its supply fails.
//!
//! All pass air by ISO 6358 (`orifice.rs`); their poppets open in proportion over [`super::relay::BAND`].

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{CubicMetersPerSecondPascal, KilogramsPerSecond, Pascals};

use super::orifice::Orifice;
use super::relay::{BAND, Lap};

/// Adds a flow `q` from terminal `i` to terminal `j` of `n`, with its slopes in some of the terminals' pressures.
fn pass(flows: &mut [f64], jac: &mut [f64], n: usize, (i, j): (usize, usize), q: f64, slopes: &[(usize, f64)]) {
    add(flows, i, q);
    add(flows, j, -q);
    for &(k, d) in slopes {
        add(jac, i * n + k, d);
        add(jac, j * n + k, -d);
    }
}

/// A relay valve held at its pilot line's pressure. Terminals: supply, delivery, pilot (which passes no air: put its
/// line's volume there) and the atmosphere.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PilotRelay {
    terminals: [Node; 4],
    lap: Lap,
    crack: f64,
    fed: f64,
    vented: f64,
}

impl PilotRelay {
    /// Feeding `delivery` from `supply` through sonic conductance `inlet` and exhausting it through `exhaust`, both of
    /// critical pressure ratio `critical`, toward `pilot`'s pressure less `crack`.
    #[must_use]
    pub fn new(
        [supply, delivery, pilot]: [Node; 3],
        (inlet, exhaust): (CubicMetersPerSecondPascal, CubicMetersPerSecondPascal),
        critical: f64,
        crack: Pascals,
    ) -> Self {
        Self {
            terminals: [supply, delivery, pilot, Node::REFERENCE],
            lap: Lap::new(inlet, exhaust, critical),
            crack: crack.value(),
            fed: 0.0,
            vented: 0.0,
        }
    }

    /// Leaves the share `clear` of its ports open, both ways ([`Relay::set_clear`](super::Relay::set_clear)).
    pub fn set_clear(&mut self, clear: f64) {
        self.lap.clear = kn_math::det::clamp(clear, 0.0, 1.0);
    }

    /// The mass flow from the supply into the delivery, and from the delivery to the atmosphere, at the last commit.
    #[must_use]
    pub fn flows(&self) -> (KilogramsPerSecond, KilogramsPerSecond) {
        (KilogramsPerSecond::new(self.fed), KilogramsPerSecond::new(self.vented))
    }

    fn target(&self, pilot: f64) -> f64 {
        kn_math::det::max(pilot - self.crack, 0.0)
    }
}

impl Element<f64> for PilotRelay {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (s, d, x, a) = (at(v, 0), at(v, 1), at(v, 2), at(v, 3));
        let p = self.lap.pass_at(self.target(x), (s, d, a));
        let moves = if x > self.crack { 1.0 } else { 0.0 };
        let [q, qs, qd] = p.fed;
        pass(flows, jac, 4, (0, 1), q, &[(0, qs), (1, qd), (2, moves * p.by_target[0])]);
        let [w, wd, wa] = p.vented;
        pass(flows, jac, 4, (1, 3), w, &[(1, wd), (3, wa), (2, moves * p.by_target[1])]);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let p = self.lap.pass_at(self.target(at(v, 2)), (at(v, 0), at(v, 1), at(v, 3)));
        (self.fed, self.vented) = (p.fed[0], p.vented[0]);
    }
}

/// A quick-release valve. Terminals: supply, delivery and the atmosphere.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct QuickRelease {
    terminals: [Node; 3],
    inlet: Orifice,
    exhaust: Orifice,
    crack: f64,
    flow: f64,
}

impl QuickRelease {
    /// From `supply` to `delivery` through sonic conductance `inlet`, and `delivery` to the atmosphere through `exhaust`
    /// once it stands `crack` over the supply; both of critical pressure ratio `critical`.
    #[must_use]
    pub fn new(
        supply: Node,
        delivery: Node,
        (inlet, exhaust): (CubicMetersPerSecondPascal, CubicMetersPerSecondPascal),
        critical: f64,
        crack: Pascals,
    ) -> Self {
        Self {
            terminals: [supply, delivery, Node::REFERENCE],
            inlet: Orifice::new(inlet, critical),
            exhaust: Orifice::new(exhaust, critical),
            crack: crack.value(),
            flow: 0.0,
        }
    }

    /// The mass flow into its delivery at the last commit (negative while it exhausts it).
    #[must_use]
    pub fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }

    /// Its exhaust's share open at supply and delivery pressures `s` and `d`, and its slope in `d` (in `s`, minus it).
    fn lifted(&self, s: f64, d: f64) -> (f64, f64) {
        let x = (d - s - self.crack) / BAND;
        if x <= 0.0 {
            (0.0, 0.0)
        } else if x >= 1.0 {
            (1.0, 0.0)
        } else {
            (x, 1.0 / BAND)
        }
    }
}

impl Element<f64> for QuickRelease {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (s, d, a) = (at(v, 0), at(v, 1), at(v, 2));
        let (q, qs, qd) = self.inlet.one_way(s, d);
        pass(flows, jac, 3, (0, 1), q, &[(0, qs), (1, qd)]);
        let (open, slope) = self.lifted(s, d);
        let (w, wd, wa) = self.exhaust.one_way(d, a);
        pass(flows, jac, 3, (1, 2), open * w, &[(1, open * wd + slope * w), (2, open * wa), (0, -slope * w)]);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let (s, d, a) = (at(v, 0), at(v, 1), at(v, 2));
        self.flow = self.inlet.one_way(s, d).0 - self.lifted(s, d).0 * self.exhaust.one_way(d, a).0;
    }
}

/// A check valve: air passes from its first terminal to its second and not back.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct GasCheck {
    terminals: [Node; 2],
    orifice: Orifice,
    flow: f64,
}

impl GasCheck {
    /// From `inlet` to `outlet` through sonic conductance `conductance` of critical pressure ratio `critical`.
    #[must_use]
    pub fn new(inlet: Node, outlet: Node, conductance: CubicMetersPerSecondPascal, critical: f64) -> Self {
        Self { terminals: [inlet, outlet], orifice: Orifice::new(conductance, critical), flow: 0.0 }
    }

    /// The mass flow through it at the last commit.
    #[must_use]
    pub fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }
}

impl Element<f64> for GasCheck {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, by_inlet, by_outlet) = self.orifice.one_way(at(v, 0), at(v, 1));
        pass(flows, jac, 2, (0, 1), q, &[(0, by_inlet), (1, by_outlet)]);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = self.orifice.one_way(at(v, 0), at(v, 1)).0;
    }
}
