//! A hydrostatic steering unit: a tractor's or a loader's steering wheel has no rod to its wheels, only oil (Danfoss, *OSPB, OSPC, OSPF, OSPD
//! and OSPR steering units*, technical information; Merritt, *Hydraulic Control Systems*, 1967, sections 3.10 and 5.2).
//!
//! The wheel turns a spool in a sleeve against centring springs. The further it is ahead of the sleeve, the wider the way for the pump's oil,
//! through a gerotor whose rotor turns the sleeve after it. So what goes to the ram is the gerotor's displacement for each turn of
//! the wheel, whatever the load is, and it stops when the wheel does.
//!
//! - **Its ports are shut** with the wheel still: what the ground does to the ram does not reach the wheel (a non-reaction unit).
//! - **With no pump** the spool comes to its stop in the sleeve and the wheel turns the gerotor itself: a hand pump, whose torque is its
//!   displacement times the ram's pressure. A check from the tank, outside it, feeds that.
//! - **Amplified** ([`SteeringSpec::amplified`]): beside the gerotor's flow the spool passes a fixed multiple of it, so that a big machine's
//!   rams take no more turns than a small one's. By hand only the gerotor's own goes.
//! - **Its load signal** is the working port's pressure, let down to the tank with the wheel still ([`super::PriorityValve`] reads it).

use kn_net_core::stamp::{at, between, soft_positive};
use kn_net_core::{Ctx, Element, Node, PortKind};
use kn_units::{CubicMetersPerRadian, CubicMetersPerSecond, NewtonMeters, Radians};

use super::splits::stamp;
use crate::Fluid;
use crate::orifice::{CD, VALVE_TRANSITION, orifice_flow};

/// How far the wheel turns the spool before its way opens, and to its stop in the sleeve, rad (2° and 12°, estimates of the class).
const DEAD: f64 = 0.035;
const STOP: f64 = 0.21;
/// The drop across the way in at the rated flow, open as far as the stop, Pa: half the 7 bar that a priority valve holds for it.
const DROP: f64 = 3.5e5;
/// The way back's area over the way in's, and what a shut land still passes, as a share of either.
const BACK: f64 = 1.5;
/// The width of the load check's opening, Pa.
const SOFT: f64 = 2e3;
/// The signal line's conductance, m³/(s·Pa): 0.2 L/min at a bar.
const SIGNAL: f64 = 3.3e-11;

/// A steering unit's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SteeringSpec {
    /// What its gerotor passes for each radian of the wheel.
    pub displacement: CubicMetersPerRadian,
    /// All that goes to the ram over what goes through the gerotor: 1 with no amplifier.
    pub amplified: f64,
    /// The flow it is made for.
    pub rated: CubicMetersPerSecond,
    /// The torque that brings its spool to the stop, against its centring springs.
    pub springs: NewtonMeters,
    /// How stiff the gerotor's drive is once the spool is at its stop, N·m/rad.
    pub drive: f64,
    /// What slips past its rotor, m³/(s·Pa).
    pub slip: f64,
}

impl SteeringSpec {
    /// One of `cc` cm³ a turn made for `lpm` L/min, `amplified` times its gerotor's flow in all (2 N·m to its stop, and 5 mL/min of slip a bar:
    /// estimates of the class).
    #[must_use]
    pub fn sized(cc: f64, lpm: f64, amplified: f64) -> Self {
        Self {
            displacement: CubicMetersPerRadian::from_cc_per_rev(cc),
            amplified: kn_math::det::max(amplified, 1.0),
            rated: CubicMetersPerSecond::from_liters_per_minute(lpm),
            springs: NewtonMeters::new(2.0),
            drive: 1_500.0,
            slip: 5e-6 / 60.0 / 1e5,
        }
    }
}

/// A steering unit. Terminals: the pump, the tank, the port that a positive turn of the wheel fills, the other one, the load signal. Its mechanical
/// port is the steering wheel's shaft.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SteeringUnit {
    terminals: [Node; 5],
    spec: SteeringSpec,
    fluid: Fluid,
    /// The way in's area at the stop, m².
    area: f64,
    /// How far the spool is ahead of the sleeve, rad.
    ahead: f64,
    rate: f64,
    angle: f64,
    flow: f64,
    torque: f64,
}

/// Where the spool stands at a step's end, how far that falls for each pascal more from the pump to the port, and the gerotor's flow with
/// its slope in that drop.
#[derive(Clone, Copy, Default)]
struct Metered {
    /// How far ahead it is, in the way the wheel turns it.
    y: f64,
    dy: f64,
    flow: f64,
    slope: f64,
}

impl SteeringUnit {
    /// One of `spec` between the pump, the tank, the port that a positive turn fills, the other one, and the load signal.
    #[must_use]
    pub fn new(terminals: [Node; 5], spec: SteeringSpec, fluid: Fluid) -> Self {
        let through = CD * libm::sqrt(2.0 * DROP / fluid.density.value());
        let area = spec.rated.value() / spec.amplified / through;
        Self { terminals, spec, fluid, area, ahead: 0.0, rate: 0.0, angle: 0.0, flow: 0.0, torque: 0.0 }
    }

    /// The flow into its port, positive into the one that a positive turn fills, at the last commit.
    #[must_use]
    pub const fn flow(&self) -> CubicMetersPerSecond {
        CubicMetersPerSecond::new(self.flow)
    }

    /// What the wheel is turned against, along its positive turn, at the last commit: its springs, and by hand its oil.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// How far its spool is ahead of its sleeve.
    #[must_use]
    pub const fn ahead(&self) -> Radians {
        Radians::new(self.ahead)
    }

    /// The way in's area with the spool `y` ahead, m², and its slope.
    fn open(&self, y: f64) -> (f64, f64) {
        let k = self.area / (STOP - DEAD);
        if y <= DEAD {
            (0.0, 0.0)
        } else if y >= STOP {
            (self.area, 0.0)
        } else {
            (k * (y - DEAD), k)
        }
    }

    /// What the wheel presses the gerotor's oil up by past the stop, Pa, and its slope.
    fn pressed(&self, y: f64) -> (f64, f64) {
        let k = self.spec.drive / self.spec.displacement.value();
        if y <= STOP { (0.0, 0.0) } else { (k * (y - STOP), k) }
    }

    /// The flow through a square metre at `drop`, none back, and its slope.
    fn law(&self, drop: f64) -> (f64, f64) {
        let (dp, by) = soft_positive(drop, SOFT);
        let (q, g) = orifice_flow(1.0, dp, self.fluid.density.value(), VALVE_TRANSITION);
        (q, g * by)
    }

    /// Where the wheel has the spool, ahead of a sleeve that stood still over the step: which way, and how far.
    fn turned(&self, dt: f64) -> (f64, f64) {
        let y = self.ahead + self.rate * dt;
        if y < 0.0 { (-1.0, -y) } else { (1.0, y) }
    }

    /// The step's end for a wheel `far` ahead: the sleeve follows it by what goes through the gerotor, `D (far − y) / h` less its slip, and that is
    /// what the way in passes at `drop` and what the wheel adds. Both sides are monotone in `y`, so there is one, between 0 and `far`.
    fn meter(&self, far: f64, drop: f64, dt: f64) -> Metered {
        let turns = self.spec.displacement.value() / dt;
        let slip = self.spec.slip;
        let off = |y: f64| {
            let ((a, da), (p, dp)) = (self.open(y), self.pressed(y));
            let (q, g) = self.law(drop + p);
            let through = turns * (far - y) - slip * p;
            (through - a * q, -turns - slip * dp - da * q - a * g * dp, a * g, (through, -turns - slip * dp))
        };
        let (mut low, mut high, mut y) = (0.0, far, kn_math::det::clamp(self.ahead.abs(), 0.0, far));
        for _ in 0..60 {
            let (miss, slope, ..) = off(y);
            if miss > 0.0 {
                low = y;
            } else {
                high = y;
            }
            let next = y - miss / slope;
            let next = if next > low && next < high { next } else { 0.5 * (low + high) };
            let moved = (next - y).abs();
            y = next;
            if moved < 1e-15 {
                break;
            }
        }
        let (_, slope, by, (flow, dq)) = off(y);
        let dy = by / slope;
        Metered { y, dy, flow, slope: dq * dy }
    }

    /// The step's end at terminal potentials `v`: which way the spool is, the working port, the other one, and the gerotor's flow.
    fn end(&self, ctx: &Ctx, v: &[f64]) -> (f64, [usize; 2], Metered) {
        let dt = ctx.dt.value();
        let (way, far) = self.turned(dt);
        let ports = if way > 0.0 { [2, 3] } else { [3, 2] };
        (way, ports, self.meter(far, at(v, 0) - at(v, ports[0]), dt))
    }

    /// What the wheel is turned against with the spool `y` ahead, N·m.
    fn holds(&self, y: f64) -> f64 {
        self.spec.springs.value() * kn_math::det::min(y / STOP, 1.0)
            + self.pressed(y).0 * self.spec.displacement.value()
    }

    /// The amplifier's flow beside the gerotor's, with its slope in the drop.
    fn beside(&self, m: &Metered, drop: f64) -> (f64, f64) {
        let more = self.spec.amplified - 1.0;
        let ((a, da), (q, g)) = (self.open(m.y), self.law(drop));
        (more * a * q, more * (a * g + da * m.dy * q))
    }
}

impl Element<f64> for SteeringUnit {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (_, [port, other], m) = self.end(ctx, v);
        let (q, g) = self.beside(&m, at(v, 0) - at(v, port));
        between(flows, jac, 5, (0, port), m.flow + q, m.slope + g);
        // The way back opens with the way in.
        let (a, da) = self.open(m.y);
        let (q, g) = orifice_flow(
            BACK * self.spec.amplified,
            at(v, other) - at(v, 1),
            self.fluid.density.value(),
            VALVE_TRANSITION,
        );
        let by = q * da * m.dy;
        stamp(flows, jac, 5, (other, 1), (a * q, a * g), &[(0, by), (port, -by)]);
        // The signal: the working port's pressure as the way opens, the tank's with it shut.
        let (share, ds) = if m.y > 2.0 * DEAD { (1.0, 0.0) } else { (m.y / (2.0 * DEAD), 0.5 / DEAD) };
        for (to, part, sign) in [(port, share, 1.0), (1, 1.0 - share, -1.0)] {
            let drop = at(v, 4) - at(v, to);
            let by = sign * SIGNAL * ds * m.dy * drop;
            stamp(flows, jac, 5, (4, to), (SIGNAL * part * drop, SIGNAL * part), &[(0, by), (port, -by)]);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let (way, [port, _], m) = self.end(ctx, v);
        self.flow = way * (m.flow + self.beside(&m, at(v, 0) - at(v, port)).0);
        self.torque = way * self.holds(m.y);
        self.ahead = way * m.y;
    }

    fn port(&self) -> Option<PortKind> {
        Some(PortKind::Rotary)
    }

    fn set_motion(&mut self, rate: f64, position: f64) {
        self.rate = rate;
        self.angle = position;
    }

    fn motion(&self) -> (f64, f64) {
        (self.rate, self.angle)
    }

    fn effort(&self, ctx: &Ctx, v: &[f64]) -> f64 {
        let (way, _, m) = self.end(ctx, v);
        -way * self.holds(m.y)
    }
}
