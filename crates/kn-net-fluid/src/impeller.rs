//! A centrifugal pump: an impeller's head less what its passages lose, by the affinity laws (White, *Fluid Mechanics*,
//! 8th ed., 2016, §11.3 and §11.5). Its head falls as a parabola from `p₀` shut off to nothing at free delivery `Q₀`, and at
//! another speed the one goes as `ω²` and the other as `ω`:
//!
//! `Δp = p₀ (ω/ω₀)² − p₀ (Q/Q₀) |Q/Q₀|`,
//!
//! so it is a drag with a pressure behind it, and standing still a drag alone: a circuit's hot water can still rise through
//! it. The water in the circuit has to be got moving and goes on moving when the pump stops: `ρ l / A` of the passages it
//! runs through, taken with the flow the last step ended at (backward Euler), and solved with the drag in closed form. That
//! also keeps Newton's method out of the endless swing it falls into about a square-root law at no flow.
//!
//! An impeller with gas in its eye throws less: `prime`, 0 to 1, is the share of its head left. Its shaft's torque is not
//! given: an engine's own friction is measured with its water pump turning.
//!
//! A **stroked** pump ([`Impeller::stroked`]), an engine's lift pump, is the other kind: a spring drives its diaphragm, so
//! its pressure is the same at any speed, and its valves let nothing back. What it moves goes with its speed, falling to
//! nothing at the spring's pressure by the same parabola; stopped, fuel can still be drawn through its valves.

use kn_units::{CubicMetersPerSecond, Meters, Pascals, RadiansPerSecond};

use super::Fluid;
use kn_net_core::stamp::{at, between};
use kn_net_core::{Ctx, Element, Node};

/// What a stroked pump's shut valves pass of what open ones would.
const SEEPS: f64 = 1e-6;

/// A centrifugal pump between two nodes.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Impeller {
    terminals: [Node; 2],
    head: f64,
    rated: f64,
    /// The drag's part in the square of the flow, Pa·s²/m⁶, and in the flow, Pa·s/m³.
    drag: [f64; 2],
    /// The circuit's water, Pa·s²/m³.
    column: f64,
    /// True with a spring behind it and valves on both sides.
    stroked: bool,
    speed: f64,
    prime: f64,
    flow: CubicMetersPerSecond,
}

impl Impeller {
    /// A pump from `inlet` to `outlet` for `fluid`: `head` shut off and `free` flowing against nothing, both at `rated`, in
    /// a circuit whose passages are `length` long and `bore` wide in all.
    #[must_use]
    pub fn new(
        (inlet, outlet): (Node, Node),
        head: Pascals,
        free: CubicMetersPerSecond,
        rated: RadiansPerSecond,
        (length, bore): (Meters, Meters),
        fluid: Fluid,
    ) -> Self {
        let area = 0.25 * core::f64::consts::PI * bore.value() * bore.value();
        let free = free.value().max(1e-12);
        // Slow flow is laminar: Hagen and Poiseuille's `128 μ l / (π d⁴)`.
        let laminar = 32.0 * fluid.viscosity.value() * length.value() / (area * bore.value() * bore.value());
        Self {
            terminals: [inlet, outlet],
            head: head.value(),
            rated: rated.value().max(1e-9),
            drag: [head.value() / (free * free), laminar],
            column: fluid.density.value() * length.value() / area,
            stroked: false,
            speed: 0.0,
            prime: 1.0,
            flow: CubicMetersPerSecond::ZERO,
        }
    }

    /// The same with a spring's pressure `head` at any speed, `free` against nothing at `rated`, and valves that let
    /// nothing back.
    #[must_use]
    pub fn stroked(
        terminals: (Node, Node),
        head: Pascals,
        free: CubicMetersPerSecond,
        rated: RadiansPerSecond,
        line: (Meters, Meters),
        fluid: Fluid,
    ) -> Self {
        Self { stroked: true, ..Self::new(terminals, head, free, rated, line, fluid) }
    }

    /// Turns it at `speed`, with the share `prime` of its head left by the gas in it, for the coming step.
    pub fn drive(&mut self, speed: RadiansPerSecond, prime: f64) {
        (self.speed, self.prime) = (speed.value(), prime.clamp(0.0, 1.0));
    }

    /// The flow through it.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }

    /// The flow at the end of a step of `dt` with `rise` pascals from its inlet to its outlet, and its slope in the fall
    /// from the one to the other.
    fn law(&self, rise: f64, dt: f64) -> (f64, f64) {
        let x = self.speed / self.rated;
        if !self.stroked {
            return self.driven(self.prime * self.head * x * x - rise, 1.0, dt);
        }
        let through = self.driven(-rise, 1.0, dt);
        let moved = if x > 1e-3 { self.driven(self.prime * self.head - rise, 1.0 / (x * x), dt) } else { through };
        let (q, g) = if moved.0 > through.0 { moved } else { through };
        // The valves shut: all but a drop held back, which keeps the slope from vanishing.
        if q > 0.0 { (q, g) } else { (SEEPS * q, SEEPS * g) }
    }

    /// The flow and its slope with `drive` pascals behind it and `square` times its own square drag.
    fn driven(&self, drive: f64, square: f64, dt: f64) -> (f64, f64) {
        let pushed = self.column / dt;
        let drive = drive + pushed * self.flow.value();
        let square = square * self.drag[0];
        let b = self.drag[1] + pushed;
        // The root of `square q² + b q = |drive|`, without the difference of near numbers.
        let q = 2.0 * drive.abs() / (b + libm::sqrt(b * b + 4.0 * square * drive.abs()));
        (q * drive.signum(), 1.0 / (2.0 * square * q + b))
    }
}

impl Element<f64> for Impeller {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, g) = self.law(at(v, 1) - at(v, 0), ctx.dt.value());
        between(flows, jac, 2, (0, 1), q, g);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.flow = CubicMetersPerSecond::new(self.law(at(v, 1) - at(v, 0), ctx.dt.value()).0);
    }
}
