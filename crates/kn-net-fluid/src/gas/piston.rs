//! A piston air compressor's pump on a shaft: one stage or two, with what its clearance keeps back, what it takes to turn it, how hot it gets and
//! what running it past its duty does to it (Bloch & Hoefner, *Reciprocating Compressors*, Gulf, 1996, chs. 2 and 3; ISO 1217 for free air
//! delivery).
//!
//! **A cylinder** draws `D` and squeezes it as `p Vⁿ` until its delivery valve lifts at the line's pressure. What is left over the piston at its
//! top, a share `c` of `D`, has to swell back to the intake's pressure before any fresh air comes in, so it draws only
//!
//! `η = 1 + c − c (p₂/p₁)^(1/n)`
//!
//! of its stroke, less what its rings and valves let back: which is why one stage gives out near 10 bar, and why two are used above that.
//! The air it draws is warmed by the head it passes, and there is less of it for that.
//!
//! **On its shaft** each piston pushes back with the pressure that is over it at that angle: nothing on the way down, a peak near
//! the top. [`PistonCompressor`] gives the mean of that over the step it is in, so that the shaft feels every stroke and still pays each one's
//! work to the joule. A motor that has to start against a full line meets that peak at once: an unloader ([`PistonCompressor::unload`]) holds
//! its intake valves open until it is up to speed.
//!
//! **Two stages** pass the air through a finned pipe between them, whose pressure finds its own place: the second takes away what the first brings.
//!
//! **Its heat.** A third of the squeezing's work and all its rubbing go into the head, which its flywheel's fan cools. Small ones are sold for a
//! half to three quarters of the time running. Run on, the head passes 150 °C and the air leaves at over 200: the oil that goes with it bakes onto
//! the valves as carbon, they no longer seat, and the air that then goes back and forth through them makes the head hotter still.

use core::f64::consts::{PI, TAU};

use kn_math::det;
use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node, PortKind};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, JoulesPerKelvin, Kelvin, KilogramsPerSecond, NewtonMeters, Pascals,
    RadiansPerSecond, WattsPerKelvin,
};

use super::air::{ATMOSPHERE, Gas, REFERENCE_DENSITY};

/// The squeezing's exponent in a finned cylinder, between a cooled one's and air's own 1.4.
const EXPONENT: f64 = 1.3;
/// What it loses through its intake valve and has to push over at its delivery valve, shares of the pressure on each.
const VALVES: (f64, f64) = (0.95, 1.05);
/// What its rings let past at one bar over the crankcase, a share of its stroke (**estimate**).
const RINGS: f64 = 0.006;
/// How far the head warms the air that comes in and cools what goes out, shares of the difference (**estimates**).
const WARMS: f64 = 0.25;
const COOLS: f64 = 0.35;
/// The share of the squeezing that goes into the head's metal (**estimate**).
const INTO_HEAD: f64 = 0.33;
/// What it rubs away: a mean pressure over the strokes, Pa, and a share of the squeezing (**estimates**: together a sixth at full pressure).
const RUBS: (f64, f64) = (0.25e5, 0.06);
/// What the head loses to still air, a share of what its fan takes at its rated speed.
const STILL: f64 = 0.2;
/// The air's temperature past which the oil in it bakes onto the valves, K, how many kelvins double that, and how long a valve lasts there, s
/// (**estimates**: makers ask for it to stay under 180 to 200 °C, and mineral oil ages twice as fast every 10 K).
const BAKES: (f64, f64, f64) = (453.15, 10.0, 20_000.0 * 3_600.0);
/// The most that goes back through a delivery valve full of carbon, a share of the stroke.
const PASSES: f64 = 0.5;
/// How much of the way back to the air's temperature the pipe between two stages cools what goes through it.
const BETWEEN: f64 = 0.8;
/// How many parts a step's turn is looked at in.
const PARTS: u32 = 8;

/// A piston compressor's pump.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PistonSpec {
    /// What its first stage's pistons sweep in a turn.
    pub swept: CubicMeters,
    /// What its second stage's sweeps, none for one stage.
    pub second: Option<CubicMeters>,
    /// How many pistons its first stage has, evenly round the turn.
    pub pistons: u8,
    /// What is left over a piston at its top, a share of what it sweeps.
    pub clearance: f64,
    /// The volume of the pipe between its stages.
    pub between: CubicMeters,
    /// What its head holds.
    pub holds: JoulesPerKelvin,
    /// What its fan takes from its head at its rated speed, and that speed.
    pub cooling: (WattsPerKelvin, RadiansPerSecond),
}

impl PistonSpec {
    /// A pump of `pistons` in one stage that sweeps `swept` a turn, run at `speed`: a twentieth left over its pistons, and fins for some
    /// 60 % of the time at 8 bar (**estimates**, from makers' sizes).
    #[must_use]
    pub fn single(swept: CubicMeters, pistons: u8, speed: RadiansPerSecond) -> Self {
        // What it sweeps in a second sets the heat it makes.
        let rate = swept.value() * speed.value() / TAU;
        Self {
            swept,
            second: None,
            pistons,
            clearance: 0.05,
            between: CubicMeters::new(1e-3),
            holds: JoulesPerKelvin::new(1.0e6 * rate),
            cooling: (WattsPerKelvin::new(820.0 * rate), speed),
        }
    }

    /// The same first stage with a second behind it, sized to share the work evenly at `rated` gauge pressure.
    #[must_use]
    pub fn two_stage(swept: CubicMeters, pistons: u8, speed: RadiansPerSecond, rated: Pascals) -> Self {
        let rise = 1.0 + rated.value() / ATMOSPHERE.value();
        let second = CubicMeters::new(swept.value() / rise.sqrt() * (1.0 + 0.1 * BETWEEN));
        Self { second: Some(second), ..Self::single(swept, pistons, speed) }
    }
}

/// What one stage does with the air.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Stage {
    /// The share of its stroke it draws, and how that changes with the delivery's pressure, 1/Pa.
    draws: (f64, f64),
    /// The share of its stroke that fills, whatever leaks and warms of it, the air as it leaves, K, and the work in a cubic metre filled, J.
    fills: f64,
    leaves: f64,
    work: f64,
}

/// A piston compressor's pump, delivering into a node.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PistonCompressor {
    terminals: [Node; 1],
    spec: PistonSpec,
    constant: f64,
    /// The air it draws: its pressure, Pa absolute, and its temperature, K.
    air: (f64, f64),
    rate: f64,
    angle: f64,
    /// The pressure between its stages, Pa absolute.
    middle: f64,
    head: f64,
    leaves: f64,
    flow: f64,
    torque: f64,
    /// The carbon on its delivery valves, 0 clean to 1.
    carbon: f64,
    unloaded: bool,
}

impl PistonCompressor {
    /// A pump of `spec` that delivers `gas` into `line`, drawing it at `pressure` (absolute) and `temperature`, cold.
    #[must_use]
    pub fn new(line: Node, spec: PistonSpec, gas: Gas, (pressure, temperature): (Pascals, Kelvin)) -> Self {
        let (p, t) = (pressure.value(), temperature.value());
        Self {
            terminals: [line],
            spec,
            constant: gas.constant.value(),
            air: (p, t),
            rate: 0.0,
            angle: 0.0,
            middle: p,
            head: t,
            leaves: t,
            flow: 0.0,
            torque: 0.0,
            carbon: 0.0,
            unloaded: false,
        }
    }

    /// The air round it.
    pub const fn set_air(&mut self, pressure: Pascals, temperature: Kelvin) {
        self.air = (pressure.value(), temperature.value());
    }

    /// Holds its intake valves open, so that it turns freely and gives nothing, or lets them go.
    pub const fn unload(&mut self, held: bool) {
        self.unloaded = held;
    }

    /// Whether its intake valves are held open.
    #[must_use]
    pub const fn unloaded(&self) -> bool {
        self.unloaded
    }

    /// What it delivers, at the last commit.
    #[must_use]
    pub const fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }

    /// The same as free air (ISO 8778's).
    #[must_use]
    pub const fn free_air(&self) -> CubicMetersPerSecond {
        CubicMetersPerSecond::new(self.flow / REFERENCE_DENSITY.value())
    }

    /// The torque it took from its shaft over the last step.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// Its head's temperature, and that of the air as it leaves.
    #[must_use]
    pub fn temperatures(&self) -> [Kelvin; 2] {
        [self.head, self.leaves].map(|t| Kelvin::new(t).unwrap_or(Kelvin::STANDARD_AMBIENT))
    }

    /// The carbon on its delivery valves, 0 clean to 1 not seating.
    #[must_use]
    pub const fn carbon(&self) -> f64 {
        self.carbon
    }

    /// New valves, or ones with `share` of the most carbon on them.
    pub const fn set_carbon(&mut self, share: f64) {
        self.carbon = share.clamp(0.0, 1.0);
    }

    /// The gauge pressure between its stages.
    #[must_use]
    pub fn between(&self) -> Pascals {
        Pascals::new(self.middle - ATMOSPHERE.value())
    }

    /// One stage between `from` and `to`, Pa absolute, drawing air at `cold` K.
    fn stage(&self, from: f64, to: f64, cold: f64) -> Stage {
        let into = VALVES.0 * from;
        let rise = det::max(VALVES.1 * to / into, 1.0);
        let c = self.spec.clearance;
        let swells = c * det::pow(rise, 1.0 / EXPONENT);
        // What the rings and a valve that does not seat let back, more the greater the pressure behind them.
        let back = PASSES * self.carbon * (1.0 - 1.0 / rise);
        let leaks = RINGS * (rise - 1.0) * into / ATMOSPHERE.value();
        let draws = 1.0 + c - swells - back - leaks;
        let slope = if rise > 1.0 {
            -(swells / EXPONENT + PASSES * self.carbon / rise + RINGS * rise * into / ATMOSPHERE.value()) / to
        } else {
            0.0
        };
        let warm = cold + WARMS * (self.head - cold);
        let hot = warm * det::pow(rise, (EXPONENT - 1.0) / EXPONENT);
        let work = into * EXPONENT / (EXPONENT - 1.0) * (hot / warm - 1.0);
        let draws =
            if draws > 0.0 { (VALVES.0 * draws * cold / warm, VALVES.0 * slope * cold / warm) } else { (0.0, 0.0) };
        Stage { draws, fills: det::max(1.0 + c - swells, 0.0), leaves: hot - COOLS * (hot - self.head), work }
    }

    /// What it delivers at line pressure `line`, Pa absolute, kg/s, and the slope.
    pub(crate) fn law(&self, line: f64) -> (f64, f64) {
        if self.unloaded {
            return (0.0, 0.0);
        }
        let turns = self.rate.abs() / TAU;
        let (from, cold, swept) = self.last();
        let mass = turns * swept * from / (self.constant * cold);
        let (share, slope) = self.stage(from, line, cold).draws;
        (mass * share, mass * slope)
    }

    /// What its last stage draws from, Pa, at what temperature, K, and what it sweeps in a turn, m³.
    fn last(&self) -> (f64, f64, f64) {
        match self.spec.second {
            Some(second) => (self.middle, self.cooled(), second.value()),
            None => (self.air.0, self.air.1, self.spec.swept.value()),
        }
    }

    /// The air past the pipe between its stages, K.
    fn cooled(&self) -> f64 {
        let hot = self.stage(self.air.0, self.middle, self.air.1).leaves;
        hot - BETWEEN * (hot - self.air.1)
    }

    /// The work over a piston that sweeps `swept`, from its top at angle 0, done on the shaft's way from `a` to `b`, J: what the pressure over it
    /// takes less what the crankcase gives.
    fn stroke(&self, swept: f64, (from, to): (f64, f64), a: f64, b: f64) -> f64 {
        let (into, out) = (VALVES.0 * from, det::max(VALVES.1 * to, VALVES.0 * from));
        let left = self.spec.clearance * swept;
        let over = |x: f64| left + 0.5 * swept * (1.0 - det::cos(x));
        let part = (b - a) / f64::from(PARTS);
        let mut work = 0.0;
        for k in 0..PARTS {
            let start = a + part * f64::from(k);
            let (v0, v1) = (over(start), over(start + part));
            let v = 0.5 * (v0 + v1);
            let pressure = if v1 < v0 {
                det::min(into * det::pow((left + swept) / v, EXPONENT), out)
            } else {
                det::max(out * det::pow(left / v, EXPONENT), into)
            };
            work += (pressure - self.air.0) * (v0 - v1);
        }
        work
    }

    /// The torque it takes over a step of `dt` with its line at `line`, Pa absolute, N·m, against its turning.
    fn takes(&self, line: f64, dt: f64) -> f64 {
        let way = if self.rate < 0.0 { -1.0 } else { 1.0 };
        let turns = det::min(self.rate.abs() / 2.0, 1.0);
        let swept = self.spec.swept.value() + self.spec.second.map_or(0.0, CubicMeters::value);
        let rubbing = |squeezing: f64| turns * (RUBS.0 * swept / TAU + RUBS.1 * det::max(squeezing, 0.0));
        let arc = self.rate * dt;
        if self.unloaded || arc.abs() < 1e-9 {
            return way * rubbing(0.0);
        }
        let first = if self.spec.second.is_some() { self.middle } else { line };
        let n = f64::from(self.spec.pistons.max(1));
        let each = self.spec.swept.value() / n;
        let mut work = 0.0;
        for k in 0..self.spec.pistons.max(1) {
            let a = self.angle + TAU * f64::from(k) / n;
            work += self.stroke(each, (self.air.0, first), a, a + arc);
        }
        if let Some(second) = self.spec.second {
            // Opposite the first stage's first piston.
            work += self.stroke(second.value(), (self.middle, line), self.angle + PI, self.angle + PI + arc);
        }
        work / arc + way * rubbing(self.squeezes(line) / TAU)
    }

    /// The work its air takes in a turn, J.
    pub(crate) fn squeezes(&self, line: f64) -> f64 {
        let of = |swept: f64, from: f64, to: f64, cold: f64| {
            let s = self.stage(from, to, cold);
            swept * s.work * s.fills
        };
        match self.spec.second {
            None => of(self.spec.swept.value(), self.air.0, line, self.air.1),
            Some(second) => {
                of(self.spec.swept.value(), self.air.0, self.middle, self.air.1)
                    + of(second.value(), self.middle, line, self.cooled())
            }
        }
    }

    /// Carries the pressure between its stages, its head and its valves on by `dt`.
    fn ages(&mut self, line: f64, dt: f64) {
        let turns = self.rate.abs() / TAU;
        let working = !self.unloaded && turns > 0.0;
        if self.spec.second.is_some() {
            let first = self.stage(self.air.0, self.middle, self.air.1);
            let gas = self.constant * self.air.1;
            let brought =
                if working { turns * self.spec.swept.value() * self.air.0 / gas * first.draws.0 } else { 0.0 };
            self.middle =
                det::max(self.middle + dt * gas / self.spec.between.value() * (brought - self.flow), self.air.0);
        }
        let (from, cold, _) = self.last();
        self.leaves = if working { self.stage(from, line, cold).leaves } else { self.head };
        let squeezing = if working { turns * self.squeezes(line) } else { 0.0 };
        let swept = self.spec.swept.value() + self.spec.second.map_or(0.0, CubicMeters::value);
        let heat = INTO_HEAD * squeezing + RUBS.1 * squeezing + turns * RUBS.0 * swept;
        let (fan, rated) = self.spec.cooling;
        let share = STILL + (1.0 - STILL) * det::min(self.rate.abs() / det::max(rated.value(), 1.0), 1.5);
        let loses = fan.value() * share;
        let holds = det::max(self.spec.holds.value(), 1.0);
        self.head = (self.head + dt * (heat + loses * self.air.1) / holds) / (1.0 + dt * loses / holds);
        if working {
            let (from, doubles, lasts) = BAKES;
            self.carbon = det::min(self.carbon + dt / lasts * det::pow(2.0, (self.leaves - from) / doubles), 1.0);
        }
    }
}

impl Element<f64> for PistonCompressor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (flow, slope) = self.law(det::max(at(v, 0) + ATMOSPHERE.value(), 0.1 * ATMOSPHERE.value()));
        shunt(flows, jac, 1, 0, -flow, -slope);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let line = det::max(at(v, 0) + ATMOSPHERE.value(), 0.1 * ATMOSPHERE.value());
        self.flow = self.law(line).0;
        self.torque = self.takes(line, ctx.dt.value());
        self.ages(line, ctx.dt.value());
    }

    fn port(&self) -> Option<PortKind> {
        Some(PortKind::Rotary)
    }

    fn set_motion(&mut self, rate: f64, position: f64) {
        (self.rate, self.angle) = (rate, position);
    }

    fn motion(&self) -> (f64, f64) {
        (self.rate, self.angle)
    }

    fn effort(&self, ctx: &Ctx, v: &[f64]) -> f64 {
        -self.takes(det::max(at(v, 0) + ATMOSPHERE.value(), 0.1 * ATMOSPHERE.value()), ctx.dt.value())
    }
}
