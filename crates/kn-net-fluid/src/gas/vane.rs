//! An air motor: vanes in an eccentric rotor, turned by the air they let through, on a shaft (Beater, *Pneumatic Drives*, Springer
//! 2007; Atlas Copco, *Air motors*, catalogue 8998-01).
//!
//! **The law.** Air comes in through the motor's ports, an ISO 6358 restriction ([`super::orifice`]), to the pressure `p_c` its vanes
//! feel. They sweep a volume of it away each radian and let some past, and `p_c` is where the two meet:
//!
//! `ṁ_port(p₁, p_c) = ρ(p_c) V_s ω + ṁ_leak(p_c)`,  `T = V_t (p_c − p₂) − c ω²`.
//!
//! `V_t` is a little over `V_s`, since the air goes on pushing after its port has shut. The vanes are thrown against the wall with
//! a force that goes as `ω²`.
//!
//! **What follows, with no rule for it.** The torque falls nearly in a line from stall to the free speed and the power peaks near
//! half of that. A lower pressure takes the torque with it but hardly the speed, a throttle the speed and hardly the
//! torque. The four motors [`AirMotorSpec::LZB`] is fitted to give the catalogue's table of corrections for 3 to 7 bar within
//! 0.08, which no constant was set for.
//!
//! The air leaves colder by the work it did, `ΔT = T ω / (ṁ c_p)`: some 40 K at full power, which is why these motors ice.

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node, PortKind};
use kn_units::{CubicMetersPerSecondPascal, Kelvin, KilogramsPerSecond, NewtonMeters, RadiansPerSecond, Watts};

use super::air::{ATMOSPHERE, Gas};
use super::orifice::Orifice;

/// Its ports' critical pressure ratio (ISO 6358; a short passage's), and its leaks'.
const PORTS: f64 = 0.3;
const LEAKS: f64 = 0.5;
/// The rated output and speed there of the motor [`AirMotorSpec::of`] scales, W and rad/s.
const RATED: (f64, f64) = (710.0, 1_047.2);

/// The share of its torque that a motor with no oil on its vanes loses to them (makers give their oil-free ones a tenth to a fifth less).
const DRY: f64 = 0.2;

/// An air motor's size.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirMotorSpec {
    /// The air it takes away each radian, m³ at its chambers' pressure, `V_s`.
    pub swept: f64,
    /// Its torque for each pascal, m³, `V_t`.
    pub torque: f64,
    /// The sonic conductance of its ports.
    pub ports: CubicMetersPerSecondPascal,
    /// The sonic conductance of what leaks past its vanes.
    pub leaks: CubicMetersPerSecondPascal,
    /// Its vanes' drag, N·m·s²: `c` in `c ω²`.
    pub drag: f64,
}

impl AirMotorSpec {
    /// Atlas Copco's LZB 14, 22, 33 and 42 without a gear: 0.16, 0.27, 0.39 and 0.71 kW at 6.3 bar and some 10,000 r/min, each
    /// fitted to its catalogue row (power and speed at its best, starting torque, free speed, air).
    pub const LZB: [Self; 4] = [
        Self::row([4.95e-7, 5.05e-7, 6.40e-9, 3.40e-9, 3.11e-8]),
        Self::row([7.56e-7, 9.15e-7, 7.95e-9, 4.72e-9, 3.22e-8]),
        Self::row([1.09e-6, 1.395e-6, 1.24e-8, 7.91e-9, 7.25e-8]),
        Self::row([1.48e-6, 1.717e-6, 2.89e-8, 5.18e-9, 1.88e-7]),
    ];

    const fn row([swept, torque, ports, leaks, drag]: [f64; 5]) -> Self {
        let (ports, leaks) = (CubicMetersPerSecondPascal::new(ports), CubicMetersPerSecondPascal::new(leaks));
        Self { swept, torque, ports, leaks, drag }
    }

    /// A motor that gives `power` at 6.3 bar at `speed`, scaled from the largest of [`Self::LZB`]: alike in shape, its flow goes with
    /// its power and its torque with that over its speed. A gear is one that turns slower by itself.
    #[must_use]
    pub fn of(power: Watts, speed: RadiansPerSecond) -> Self {
        let [.., m] = Self::LZB;
        let (p, w) = (power.value() / RATED.0, RATED.1 / speed.value());
        Self {
            swept: m.swept * p * w,
            torque: m.torque * p * w,
            ports: CubicMetersPerSecondPascal::new(m.ports.value() * p),
            leaks: CubicMetersPerSecondPascal::new(m.leaks.value() * p),
            drag: m.drag * p * w * w * w,
        }
    }
}

/// What it does at one pair of pressures.
#[derive(Clone, Copy, Debug, Default)]
struct Point {
    flow: f64,
    /// The flow's slopes in the pressures at its inlet and its outlet.
    slopes: [f64; 2],
    torque: f64,
}

/// An air motor on a shaft. Terminals: its inlet and its exhaust.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct AirMotor {
    terminals: [Node; 2],
    spec: AirMotorSpec,
    ports: Orifice,
    leaks: Orifice,
    gas: Gas,
    /// How far its valve is open, and which way it turns by the sign.
    valve: f64,
    air: Kelvin,
    rate: f64,
    angle: f64,
    flow: f64,
    torque: f64,
    /// How dry its vanes are, 0 to 1.
    #[serde(default)]
    dry: f64,
}

impl AirMotor {
    /// A motor of `spec` between `inlet` and `exhaust`, its valve shut, `gas` reaching it at `air`.
    #[must_use]
    pub fn new([inlet, exhaust]: [Node; 2], spec: AirMotorSpec, gas: Gas, air: Kelvin) -> Self {
        let mut ports = Orifice::new(spec.ports, PORTS);
        let mut leaks = Orifice::new(spec.leaks, LEAKS);
        ports.set_temperature(air);
        leaks.set_temperature(air);
        let (valve, rate, angle, flow, torque) = (0.0, 0.0, 0.0, 0.0, 0.0);
        Self { terminals: [inlet, exhaust], spec, ports, leaks, gas, valve, air, rate, angle, flow, torque, dry: 0.0 }
    }

    /// Opens its valve to `share`, −1 to 1: backwards below nothing.
    pub fn set_valve(&mut self, share: f64) {
        self.valve = kn_math::det::clamp(share, -1.0, 1.0);
    }

    /// Tells it how much of the oil film on its vanes is left, 0 to 1.
    pub fn set_film(&mut self, share: f64) {
        self.dry = 1.0 - kn_math::det::clamp(share, 0.0, 1.0);
    }

    /// The air through it at the last commit.
    #[must_use]
    pub const fn flow(&self) -> KilogramsPerSecond {
        KilogramsPerSecond::new(self.flow)
    }

    /// The torque it gave its shaft at the last commit.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// The temperature of the air it let out at the last commit.
    #[must_use]
    pub fn exhaust(&self) -> Kelvin {
        let carried = self.flow * self.gas.specific_heat().value();
        let fall = if carried > 1e-3 { (self.torque * self.rate / carried).max(0.0) } else { 0.0 };
        Kelvin::new(self.air.value() - fall.min(0.4 * self.air.value())).unwrap_or(self.air)
    }

    /// The pressure over its vanes and all that follows, from gauge pressures `p1` at its inlet and `p2` at its exhaust.
    fn point(&self, p1: f64, p2: f64) -> Point {
        let way = if self.valve < 0.0 { -1.0 } else { 1.0 };
        // The way its air turns it.
        let rate = way * self.rate;
        let drag = -self.spec.drag * self.rate * self.rate.abs();
        let open = self.valve.abs();
        if open <= 0.0 {
            // Shut, the vanes only churn.
            return Point { torque: drag, ..Point::default() };
        }
        let per_pascal = self.spec.swept * rate / (self.gas.constant.value() * self.air.value());
        // The flow into its chambers less what leaves them, falling as their pressure rises.
        let left = |pc: f64| {
            let (inn, d1, dc) = self.ports.law(p1, pc);
            let (out, dc_out, d2) = self.leaks.law(pc, p2);
            let swept = per_pascal * (pc + ATMOSPHERE.value());
            (open * inn - out - swept, [open * d1, open * dc - dc_out - per_pascal, -d2], open * inn)
        };
        // Driven backwards by its load it pumps, and its chambers stand over its supply.
        let (mut low, mut high) = (p2.min(p1), p1.max(p2));
        if rate < 0.0 {
            high += 3.0 * (high + ATMOSPHERE.value());
        }
        low = low.min(-0.999 * ATMOSPHERE.value()).max(-ATMOSPHERE.value());
        let mut pc = 0.5 * (low.max(p2) + high);
        for _ in 0..60 {
            let (rest, [_, by, _], _) = left(pc);
            if rest > 0.0 {
                low = pc
            } else {
                high = pc
            }
            let newton = if by < 0.0 { pc - rest / by } else { f64::NAN };
            let next = if newton > low && newton < high { newton } else { 0.5 * (low + high) };
            if (next - pc).abs() <= 1e-13 * (pc.abs() + ATMOSPHERE.value()) {
                pc = next;
                break;
            }
            pc = next;
        }
        let (_, [d1, dc, d2], flow) = left(pc);
        // How the chambers follow the pressures either side.
        let follow = |d: f64| if dc < 0.0 { -d / dc } else { 0.0 };
        let (_, into, back) = self.ports.law(p1, pc);
        let slopes = [open * (into + back * follow(d1)), open * back * follow(d2)];
        Point { flow, slopes, torque: way * (1.0 - DRY * self.dry) * self.spec.torque * (pc - p2) + drag }
    }
}

impl Element<f64> for AirMotor {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let p = self.point(at(v, 0), at(v, 1));
        let [by_in, by_out] = p.slopes;
        add(flows, 0, p.flow);
        add(flows, 1, -p.flow);
        add(jac, 0, by_in);
        add(jac, 1, by_out);
        add(jac, 2, -by_in);
        add(jac, 3, -by_out);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let p = self.point(at(v, 0), at(v, 1));
        (self.flow, self.torque) = (p.flow, p.torque);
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
        self.point(at(v, 0), at(v, 1)).torque
    }
}
