//! An air spring and the valve that keeps its vehicle level (Wong, *Theory of Ground Vehicles*, 4th ed., ch. 7; Continental and
//! Firestone's engineering manuals for rolling-lobe springs).
//!
//! **The spring** is a rubber bellows rolling down a piston. Its force is its gauge pressure on its effective area, and that area is by the
//! gas's own work the slope of its volume in its height, `F = p dV/dh`, so the two are one curve here and no energy is made. What it
//! holds is a [`Space`]: over a bump its air has no time to pass its walls' heat, and the spring is `γ/1` times as stiff as over a
//! minute. Since the stiffness, `γ p A²/V`, goes with the pressure and that with the load, an empty lorry and a full one bounce at
//! nearly the same rate, 1.2 to 1.5 Hz, where one on leaves goes from two to four.
//!
//! **The levelling valve** has a lever to the axle. Past a small slack either way it feeds the spring or lets it out, through a small
//! passage, so that a load is taken up in some ten seconds and a bump is not.
//!
//! **The duplex check** between the two springs of a bogie stays shut while a curve presses one more than the other, and opens past
//! 1.47 bar (Prado and others, IAVSD 2011, on São Paulo's metro cars; Docquier, 2010: 1 to 2.25), so that when one bursts the other
//! empties too and the coach comes down level.

use kn_net_core::stamp::{add, at, shunt};
use kn_net_core::{Ctx, Element, Node, PortKind};
use kn_units::{
    CubicMeters, CubicMetersPerSecondPascal, Kelvin, Kilograms, KilogramsPerSecond, Meters, Newtons, NewtonsPerMeter,
    Pascals, SquareMeters,
};

use super::air::Gas;
use super::orifice::Orifice;
use super::receiver::Walls;
use super::space::Space;

/// A levelling valve's critical pressure ratio.
const CRITICAL: f64 = 0.3;

/// An air spring's size.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BellowsSpec {
    /// Its height as its maker means it to stand.
    pub height: Meters,
    /// Its effective area there.
    pub area: SquareMeters,
    /// How much of that area it loses for each metre it stands higher, 1/m: the lobe rolls up on the piston's flare.
    pub taper: f64,
    /// The air it holds there, with its piston's and any tank's beside it.
    pub volume: CubicMeters,
    /// The height at which its bump stop meets, and that stop's stiffness.
    pub stop: (Meters, NewtonsPerMeter),
}

impl BellowsSpec {
    /// A trailer axle's rolling-lobe spring: 25 kN at 4.5 bar and 300 mm, 14 L, on a rubber stop at 200 mm (typical figures, not one
    /// maker's).
    pub const TRAILER: Self = Self {
        height: Meters::new(0.300),
        area: SquareMeters::new(0.0556),
        taper: 0.6,
        volume: CubicMeters::new(0.014),
        stop: (Meters::new(0.200), NewtonsPerMeter::new(1.5e6)),
    };

    /// A coach's, under one side of its body on a bogie: Docquier's test case (*Multiphysics Modelling of Multibody Systems:
    /// Application to Railway Pneumatic Suspensions*, Louvain, 2010, table 2.1), 0.13 m² of area that its height does not change and
    /// 11.6 L, with a tank of 27 L behind 1 m of 18 mm pipe beside it. Its height and the rubber it comes down on 25 mm lower are
    /// estimates.
    pub const COACH: Self = Self {
        height: Meters::new(0.200),
        area: SquareMeters::new(0.13),
        taper: 0.0,
        volume: CubicMeters::new(0.0116),
        stop: (Meters::new(0.175), NewtonsPerMeter::new(4.0e6)),
    };

    /// `count` of these side by side on one line of air, as one.
    #[must_use]
    pub const fn beside(self, count: f64) -> Self {
        let (from, stiffness) = self.stop;
        Self {
            area: SquareMeters::new(count * self.area.value()),
            volume: CubicMeters::new(count * self.volume.value()),
            stop: (from, NewtonsPerMeter::new(count * stiffness.value())),
            ..self
        }
    }

    /// Its effective area at height `h`, m².
    fn area_at(&self, h: f64) -> f64 {
        self.area.value() * kn_math::det::max(1.0 - self.taper * (h - self.height.value()), 0.05)
    }

    /// Its volume there, m³: the area's sum over the height.
    fn volume_at(&self, h: f64) -> f64 {
        let up = h - self.height.value();
        let v = self.volume.value() + self.area.value() * up * (1.0 - 0.5 * self.taper * up);
        kn_math::det::max(v, 0.02 * self.volume.value())
    }

    /// Its bump stop's push there, N.
    fn stop_at(&self, h: f64) -> f64 {
        let (from, stiffness) = self.stop;
        stiffness.value() * kn_math::det::max(from.value() - h, 0.0)
    }
}

/// An air spring at a node, on a slider joint: its height is the joint's position and it pushes the two apart.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct AirSpring {
    terminals: [Node; 1],
    spec: BellowsSpec,
    air: Space,
    rate: f64,
    height: f64,
    /// The height at the last commit: the step's start.
    start: f64,
    primed: bool,
    pressure: f64,
}

impl AirSpring {
    /// A spring of `spec` full of `gas` behind `walls` at `around`, slack.
    #[must_use]
    pub fn new(node: Node, spec: BellowsSpec, gas: Gas, walls: Walls, around: Kelvin) -> Self {
        let height = spec.height.value();
        let air = Space::new(spec.volume.value(), gas, walls, around.value());
        Self { terminals: [node], spec, air, rate: 0.0, height, start: height, primed: false, pressure: 0.0 }
    }

    /// The same spring pumped up to gauge pressure `pressure`.
    #[must_use]
    pub fn charged(mut self, pressure: Pascals) -> Self {
        self.air.charge(pressure.value());
        self.pressure = pressure.value();
        self
    }

    /// What it pushes with at the last commit, its bump stop's push in it.
    #[must_use]
    pub fn force(&self) -> Newtons {
        Newtons::new(self.pushes(self.pressure))
    }

    /// Its gauge pressure at the last commit: what an axle load gauge reads.
    #[must_use]
    pub const fn pressure(&self) -> Pascals {
        Pascals::new(self.pressure)
    }

    /// Its height (the multibody solver's).
    #[must_use]
    pub const fn height(&self) -> Meters {
        Meters::new(self.height)
    }

    /// The air it holds.
    #[must_use]
    pub fn air(&self) -> Kilograms {
        self.air.mass()
    }

    fn pushes(&self, p: f64) -> f64 {
        p * self.spec.area_at(self.height) + self.spec.stop_at(self.height)
    }
}

impl Element<f64> for AirSpring {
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
        let volume = self.spec.volume_at(self.start + self.rate * dt);
        let (m, by_pressure, _) = self.air.flow(at(v, 0), volume, dt);
        shunt(flows, jac, 1, 0, m, by_pressure);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let dt = ctx.dt.value();
        self.pressure = at(v, 0);
        self.air.commit(self.pressure, self.spec.volume_at(self.start + self.rate * dt), dt);
        self.start = self.height;
    }

    fn port(&self) -> Option<PortKind> {
        Some(PortKind::Linear)
    }

    fn set_motion(&mut self, rate: f64, position: f64) {
        (self.rate, self.height) = (rate, position);
        if !self.primed {
            self.primed = true;
            self.start = position;
            self.air.place(self.spec.volume_at(position));
        }
    }

    fn motion(&self) -> (f64, f64) {
        (self.rate, self.height)
    }

    fn effort(&self, _: &Ctx, v: &[f64]) -> f64 {
        self.pushes(at(v, 0))
    }
}

/// A levelling valve. Terminals: its supply and the spring it keeps.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct LevellingValve {
    terminals: [Node; 2],
    passage: Orifice,
    /// The slack either side in which it stays shut, and the height past that at which it is wide open, m.
    slack: f64,
    wide: f64,
    /// How far its vehicle stands over its set height, m.
    over: f64,
    flow: f64,
}

impl LevellingValve {
    /// A valve of sonic conductance `passage` that stays shut within `slack` of its height and is wide open `wide` past that.
    #[must_use]
    pub fn new([supply, spring]: [Node; 2], passage: CubicMetersPerSecondPascal, slack: Meters, wide: Meters) -> Self {
        Self {
            terminals: [supply, spring],
            passage: Orifice::new(passage, CRITICAL),
            slack: slack.value(),
            wide: kn_math::det::max(wide.value(), 1e-4),
            over: 0.0,
            flow: 0.0,
        }
    }

    /// Moves its lever: how far its vehicle stands over its set height, below nothing when it has sunk.
    pub const fn set_over(&mut self, over: Meters) {
        self.over = over.value();
    }

    /// The air it feeds its spring, or lets out of it below nothing, at the last commit.
    #[must_use]
    pub const fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }

    /// How far it is open, feeding over nothing and letting out below it.
    fn open(&self) -> f64 {
        let past = kn_math::det::max(self.over.abs() - self.slack, 0.0);
        -self.over.signum() * kn_math::det::min(past / self.wide, 1.0)
    }
}

impl Element<f64> for LevellingValve {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let open = self.open();
        if open > 0.0 {
            // Its own check valve keeps the spring's air when the supply is lower.
            let (q, da, db) = self.passage.one_way(at(v, 0), at(v, 1));
            add(flows, 0, open * q);
            add(flows, 1, -open * q);
            add(jac, 0, open * da);
            add(jac, 1, open * db);
            add(jac, 2, -open * da);
            add(jac, 3, -open * db);
        } else if open < 0.0 {
            let (q, da, _) = self.passage.one_way(at(v, 1), 0.0);
            add(flows, 1, -open * q);
            add(jac, 3, -open * da);
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let open = self.open();
        self.flow = if open > 0.0 {
            open * self.passage.one_way(at(v, 0), at(v, 1)).0
        } else {
            open * self.passage.one_way(at(v, 1), 0.0).0
        };
    }
}

/// A duplex check between two springs. Terminals: the two.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct DuplexCheck {
    terminals: [Node; 2],
    passage: Orifice,
    /// The difference it opens at, and the further one at which it is wide open, Pa.
    opens: f64,
    wide: f64,
    flow: f64,
}

impl DuplexCheck {
    /// Between two springs through sonic conductance `passage`: shut until one is `opens` over the other, wide open a fifth past that.
    #[must_use]
    pub fn new(springs: [Node; 2], passage: CubicMetersPerSecondPascal, opens: Pascals) -> Self {
        let opens = kn_math::det::max(opens.value(), 1.0);
        Self { terminals: springs, passage: Orifice::new(passage, CRITICAL), opens, wide: 0.2 * opens, flow: 0.0 }
    }

    /// The air passing from its first spring to its second at the last commit.
    #[must_use]
    pub const fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }

    /// What passes and its slopes in the two pressures.
    fn passes(&self, a: f64, b: f64) -> (f64, f64, f64) {
        let past = (a - b).abs() - self.opens;
        if past <= 0.0 {
            return (0.0, 0.0, 0.0);
        }
        let (q, da, db) = self.passage.law(a, b);
        let (share, slope) =
            if past < self.wide { (past / self.wide, (a - b).signum() / self.wide) } else { (1.0, 0.0) };
        (share * q, share * da + slope * q, share * db - slope * q)
    }
}

impl Element<f64> for DuplexCheck {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, da, db) = self.passes(at(v, 0), at(v, 1));
        for (row, sign) in [(0, 1.0), (1, -1.0)] {
            add(flows, row, sign * q);
            add(jac, 2 * row, sign * da);
            add(jac, 2 * row + 1, sign * db);
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = self.passes(at(v, 0), at(v, 1)).0;
    }
}
