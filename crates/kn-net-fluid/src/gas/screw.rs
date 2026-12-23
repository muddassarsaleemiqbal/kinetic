//! An oil-flooded screw compressor's air end on a shaft (Stosic, Smith & Kovacevic, *Screw Compressors*, Springer 2005, ch. 2; ISO 1217
//! for its free air delivery).
//!
//! **The law.** Each radian its rotors trap `D` of air at the pressure `p_i` behind its inlet valve, squeeze it to `D/v_i`, `v_i` the
//! ratio their ports are cut for, and open to the line at `p_d` whatever that is. With the oil taking the heat the squeezing goes as
//! `p Vⁿ`, `n` near 1.2, so each cubic metre taken in costs
//!
//! `w = p_i (v_i^(n−1) − 1) / (n − 1) + p_d / v_i − p_i`,
//!
//! the squeezing, the pushing out and what the inlet gives back. Below the pressure its ports are cut for it squeezes further than the
//! line needs, above it the line falls back into the pocket: both are in `w` and cost what they cost. The clearances leak with the
//! pressure across them.
//!
//! **Its regulator** shuts the inlet as the line comes up to its set pressure ([`ScrewSpec::holds`]). The rotors then trap thin air, deliver
//! nothing and still push against the line, so a compressor that no one draws from takes some seven tenths of its full power, as
//! modulated ones are measured to (US Department of Energy, *Improving Compressed Air System Performance*, 2016): which is why
//! site compressors also let their engine down to idle.

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node, PortKind};
use kn_units::{CubicMetersPerRadian, CubicMetersPerSecond, Kelvin, KilogramsPerSecond, NewtonMeters, Pascals};

use super::air::{ATMOSPHERE, Gas, REFERENCE_DENSITY};

/// The squeezing's exponent with oil in it, and the inlet's pressure with its valve shut, as a share of the air's (estimates).
const EXPONENT: f64 = 1.2;
const SHUT: f64 = 0.12;

/// An air end's size.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ScrewSpec {
    /// The air it traps each radian of its driving rotor.
    pub displacement: CubicMetersPerRadian,
    /// The ratio of volumes its ports are cut for.
    pub ratio: f64,
    /// What leaks back for each pascal across it, m³/(s·Pa) at its inlet's state.
    pub leakage: f64,
    /// The share of its shaft's work that reaches the air: the bearings, the seals and the stirred oil take the rest.
    pub efficiency: f64,
    /// Its regulator begins to shut the inlet at the first of these gauge pressures and has shut it at the second.
    pub holds: [Pascals; 2],
}

impl ScrewSpec {
    /// An air end that delivers `free` at `rated` gauge pressure with its rotor at `speed` rad/s: nine tenths of what it traps, as
    /// ones of a few cubic metres a minute do, its ports cut for the pressure, 0.88 of its work reaching the air, and its regulator shut
    /// 1.5 bar over it (estimates).
    #[must_use]
    pub fn delivering(free: CubicMetersPerSecond, rated: Pascals, speed: f64) -> Self {
        let trapped = free.value() / 0.9;
        let rise = (rated.value() + ATMOSPHERE.value()) / ATMOSPHERE.value();
        Self {
            displacement: CubicMetersPerRadian::new(trapped / speed),
            ratio: kn_math::det::pow(rise, 1.0 / EXPONENT),
            leakage: 0.1 * trapped / rated.value(),
            efficiency: 0.88,
            holds: [rated, Pascals::new(rated.value() + 1.5e5)],
        }
    }
}

/// A screw compressor delivering into a node.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ScrewCompressor {
    terminals: [Node; 1],
    spec: ScrewSpec,
    /// The air it draws: its pressure, Pa absolute, and its density.
    air: (f64, f64),
    constant: f64,
    rate: f64,
    angle: f64,
    flow: f64,
    torque: f64,
    opening: f64,
    /// Whether its inlet valve is stuck open, whatever its line stands at.
    #[serde(default)]
    pub stuck: bool,
}

impl ScrewCompressor {
    /// An air end of `spec` that delivers `gas` into `line`, drawing it at `pressure` (absolute) and `temperature`.
    #[must_use]
    pub fn new(line: Node, spec: ScrewSpec, gas: Gas, (pressure, temperature): (Pascals, Kelvin)) -> Self {
        let constant = gas.constant.value();
        let air = (pressure.value(), pressure.value() / (constant * temperature.value()));
        let (rate, angle, flow, torque) = (0.0, 0.0, 0.0, 0.0);
        Self { terminals: [line], spec, air, constant, rate, angle, flow, torque, opening: 1.0, stuck: false }
    }

    /// The air round its intake: high up it traps less of it.
    pub fn set_air(&mut self, pressure: Pascals, temperature: Kelvin) {
        self.air = (pressure.value(), pressure.value() / (self.constant * temperature.value()));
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

    /// The torque it took from its shaft at the last commit.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// How far its regulator has its inlet open, 0 to 1.
    #[must_use]
    pub const fn opening(&self) -> f64 {
        self.opening
    }

    /// The inlet's opening at line pressure `p`, and its slope.
    fn opens(&self, p: f64) -> (f64, f64) {
        let [from, to] = self.spec.holds.map(Pascals::value);
        let x = (p - from) / kn_math::det::max(to - from, 1.0);
        if x <= 0.0 || self.stuck {
            (1.0, 0.0)
        } else if x >= 1.0 {
            (0.0, 0.0)
        } else {
            (1.0 - x * x * (3.0 - 2.0 * x), -6.0 * x * (1.0 - x) / (to - from))
        }
    }

    /// What it delivers at line gauge pressure `p`, kg/s, and the slope. Its check valve lets nothing back.
    fn law(&self, p: f64) -> (f64, f64) {
        let (open, slope) = self.opens(p);
        let (around, density) = self.air;
        let trapped = self.spec.displacement.value() * self.rate.max(0.0) * density;
        let across = p + ATMOSPHERE.value() - around;
        let leaks = self.spec.leakage * density;
        let flow = trapped * open - leaks * across;
        if flow > 0.0 && across > 0.0 {
            (flow, trapped * slope - leaks)
        } else {
            (trapped * open * f64::from(across <= 0.0), 0.0)
        }
    }

    /// The torque it takes at line gauge pressure `p`.
    fn takes(&self, p: f64) -> f64 {
        if self.rate <= 0.0 {
            return 0.0;
        }
        let open = self.opens(p).0;
        let inlet = self.air.0 * (SHUT + (1.0 - SHUT) * open);
        let (v, n) = (self.spec.ratio, EXPONENT - 1.0);
        let squeezing = inlet * (kn_math::det::pow(v, n) - 1.0) / n;
        let out = kn_math::det::max(p + ATMOSPHERE.value(), inlet);
        let work = squeezing + out / v - inlet;
        // It comes in over the first radian a second, so that a rotor at rest is not held by what it would take.
        let turning = kn_math::det::min(self.rate, 1.0);
        turning * self.spec.displacement.value() * kn_math::det::max(work, 0.0) / self.spec.efficiency
    }
}

impl Element<f64> for ScrewCompressor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (flow, slope) = self.law(at(v, 0));
        shunt(flows, jac, 1, 0, -flow, -slope);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let p = at(v, 0);
        self.flow = self.law(p).0;
        self.torque = self.takes(p);
        self.opening = self.opens(p).0;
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

    fn effort(&self, _: &Ctx, v: &[f64]) -> f64 {
        -self.takes(at(v, 0))
    }
}
