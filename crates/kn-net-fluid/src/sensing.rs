//! Load sensing: a variable-displacement pump that holds its delivery a set margin above the highest load, and the
//! pressure compensators that give each function the flow its spool asks for whatever its load (Manring, *Hydraulic
//! Control Systems*, 2005, section 7.5; Jelali & Kroll, *Hydraulic Servo-systems*, 2003, ch. 3). Excavators, telehandlers
//! and tractors run on them.
//!
//! - **The pump** ([`SensingPump`]) is `pump.rs`'s, its displacement a share `s` of full. Its load-sensing spool weighs
//!   its outlet against the sensed load plus the margin's spring and meters its control piston, so the swash plate moves
//!   at a rate that goes with the pressure error and stops only where there is none: `ds/dt = e / (BAND · STROKE)`, no
//!   faster than a full stroke in [`STROKE`]. A second spool, the pressure cut-off, destrokes it at its highest
//!   pressure. The rate is taken at the step's end (backward Euler), so a stiff line cannot hunt with it. A torque
//!   limiter ([`SensingPump::limited`]) stops its swash short where the oil it lifts would ask its shaft for more than a
//!   set torque, `s ≤ T / (D Δp)`, so the pump gives flow up for pressure and never stalls the engine it is on
//!   (Manring, section 5.3's power-limited pump; its cam or nested springs follow this hyperbola nearly, here exactly).
//! - **A compensator** ([`Compensator`]) is a poppet its two pilots position. Ahead of a spool
//!   ([`Compensator::before`]) it throttles what is over its spring's setting across that spool, so the spool's flow
//!   follows its opening alone. Behind a spool ([`Compensator::after`]) it holds the spool's outlet at the highest load,
//!   so every spool of the bank sees the same drop, the pump's margin, and when the pump runs out of flow all of them
//!   slow by the same share rather than the heaviest load stopping ("flow sharing").
//!
//! The sensed load reaches the pump through ordinary check valves (`valves.rs`, [`super::Check`]) into a line that a
//! small leak drains, as a bank's shuttles and bleed do.

use kn_units::{CubicMetersPerRadian, CubicMetersPerSecond, NewtonMeters, Pascals, SquareMeters};

use super::Fluid;
use super::orifice::{VALVE_TRANSITION, orifice_flow};
use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node, PortKind};

use crate::shaft::{self, Film};

/// The pressure error at which the pump's control spool is fully open, Pa (2 bar; this crate's choice).
const BAND: f64 = 2e5;
/// The swash plate's full stroke at that opening, s (an axial-piston pump's data sheet gives 40 to 100 ms on stroke).
const STROKE: f64 = 0.08;
/// A compensator goes from fully open to shut over this much of pilot pressure, Pa (0.5 bar; this crate's choice).
const POPPET: f64 = 5e4;
/// The leak past a shut compensator, as a share of its full area.
const LEAK: f64 = 1e-3;

/// `x` held to 0 to 1, and its slope.
fn unit(x: f64) -> (f64, f64) {
    if x <= 0.0 {
        (0.0, 0.0)
    } else if x >= 1.0 {
        (1.0, 0.0)
    } else {
        (x, 1.0)
    }
}

/// A load-sensing pump's settings.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sensing {
    /// How far above the sensed load it holds its outlet.
    pub margin: Pascals,
    /// Its pressure cut-off: the outlet pressure it destrokes at whatever the load.
    pub cut_off: Pascals,
}

/// A load-sensing variable-displacement pump. Terminals: inlet, outlet, sensed load (which passes no flow).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SensingPump {
    terminals: [Node; 3],
    displacement: CubicMetersPerRadian,
    leakage: f64,
    efficiency: f64,
    width: f64,
    #[serde(default)]
    film: Film,
    sensing: Sensing,
    /// The pressure at which full stroke asks the shaft for the limiter's torque, Pa; infinite with no limiter.
    knee: f64,
    /// Its swash's share of full stroke at the last commit.
    stroke: f64,
    rate: f64,
    angle: f64,
    flow: CubicMetersPerSecond,
    rise: Pascals,
    /// Whether its shaft's coupling has sheared.
    #[serde(default)]
    sheared: bool,
}

impl SensingPump {
    /// A pump of `displacement` at full stroke, hydromechanical efficiency `efficiency` and a leakage that loses `slip`
    /// of its full delivery at its cut-off pressure and `rated_speed` (rad/s), as [`super::Pump`]; at no stroke.
    #[must_use]
    pub fn new(
        [inlet, outlet, load]: [Node; 3],
        displacement: CubicMetersPerRadian,
        efficiency: f64,
        slip: f64,
        rated_speed: f64,
        sensing: Sensing,
    ) -> Self {
        Self {
            terminals: [inlet, outlet, load],
            displacement,
            leakage: slip * displacement.value() * rated_speed / sensing.cut_off.value(),
            efficiency: shaft::efficiency(efficiency),
            width: shaft::width(sensing.cut_off, rated_speed),
            film: Film::new(efficiency, displacement, sensing.cut_off, rated_speed),
            sensing,
            knee: f64::INFINITY,
            stroke: 0.0,
            rate: 0.0,
            angle: 0.0,
            flow: CubicMetersPerSecond::ZERO,
            rise: Pascals::ZERO,
            sheared: false,
        }
    }

    /// The pump with a torque limiter: it asks its shaft for no more than `torque`.
    #[must_use]
    pub fn limited(self, torque: NewtonMeters) -> Self {
        let knee = torque.value() * self.efficiency / self.displacement.value();
        Self { knee: if knee > 0.0 { knee } else { f64::INFINITY }, ..self }
    }

    /// Shears its shaft's coupling, or mends it: sheared it stands still and gives no oil, whatever turns the shaft, and takes nothing from it.
    pub const fn shear(&mut self, sheared: bool) {
        self.sheared = sheared;
    }

    /// Whether its coupling has sheared.
    #[must_use]
    pub const fn sheared(&self) -> bool {
        self.sheared
    }

    /// Its stroke at the end of a step of `dt` with outlet and load at `out` and `load`, and its slopes in them.
    fn stroke_at(&self, dt: f64, out: f64, load: f64) -> (f64, f64, f64) {
        let (margin, cut) = (load + self.sensing.margin.value() - out, self.sensing.cut_off.value() - out);
        let (error, by_load) = if margin <= cut { (margin, 1.0) } else { (cut, 0.0) };
        // The control spool's opening, −1 to 1, then the swash's share, 0 to 1.
        let (opening, open_slope) = unit(0.5 * (error / BAND + 1.0));
        let (stroke, slope) = unit(self.stroke + dt / STROKE * (2.0 * opening - 1.0));
        // The limiter's stop: the swash no further than the torque allows at this pressure.
        let most = self.knee / out.max(1.0);
        if stroke > most {
            return (most, -most / out.max(1.0), 0.0);
        }
        let by_error = slope * dt / STROKE * open_slope / BAND;
        (stroke, -by_error, by_error * by_load)
    }

    /// Its delivery at a step's end, and the delivery's slopes in the potentials of its terminals.
    fn delivery(&self, dt: f64, v: &[f64]) -> (f64, [f64; 3]) {
        let full = self.displacement.value() * self.rate;
        let (stroke, by_out, by_load) = self.stroke_at(dt, at(v, 1), at(v, 2));
        let leakage = self.leakage * self.film.leaks();
        let q = full * stroke - leakage * (at(v, 1) - at(v, 0));
        (q, [leakage, full * by_out - leakage, full * by_load])
    }

    fn taken(&self, stroke: f64, rise: f64) -> f64 {
        let oil = shaft::taken(self.efficiency, self.width, self.displacement.value() * stroke, rise, self.rate);
        oil + self.film.drags(self.rate)
    }

    /// Its swash plate's share of full stroke, 0 to 1.
    #[must_use]
    pub fn stroke(&self) -> f64 {
        self.stroke
    }

    /// Its delivery, inlet to outlet.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }

    /// The pressure it raises, outlet minus inlet.
    #[must_use]
    pub fn rise(&self) -> Pascals {
        self.rise
    }

    /// The torque it takes from its shaft at the last commit.
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.taken(self.stroke, self.rise.value()))
    }

    /// Its shaft angle (the multibody solver's), for drawing its rotor.
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.angle
    }
}

impl Element<f64> for SensingPump {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn set_viscosity(&mut self, ratio: f64) {
        self.film.set(ratio);
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, slopes) = self.delivery(ctx.dt.value(), v);
        add(flows, 0, q);
        add(flows, 1, -q);
        for (col, &d) in slopes.iter().enumerate() {
            add(jac, col, d);
            add(jac, 3 + col, -d);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let dt = ctx.dt.value();
        self.flow = CubicMetersPerSecond::new(self.delivery(dt, v).0);
        self.stroke = self.stroke_at(dt, at(v, 1), at(v, 2)).0;
        self.rise = Pascals::new(at(v, 1) - at(v, 0));
    }

    fn port(&self) -> Option<PortKind> {
        Some(PortKind::Rotary)
    }

    fn set_motion(&mut self, rate: f64, position: f64) {
        self.rate = if self.sheared { 0.0 } else { rate };
        self.angle = position;
    }

    fn motion(&self) -> (f64, f64) {
        (self.rate, self.angle)
    }

    fn effort(&self, ctx: &Ctx, v: &[f64]) -> f64 {
        if self.sheared {
            return 0.0;
        }
        let stroke = self.stroke_at(ctx.dt.value(), at(v, 1), at(v, 2)).0;
        -self.taken(stroke, at(v, 1) - at(v, 0))
    }
}

/// Where a compensator sits, and what positions its poppet.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Seat {
    /// Ahead of its spool: it shuts as its outlet rises past the sensed pressure plus its spring.
    Before,
    /// Behind its spool: it opens as its inlet rises past the sensed pressure plus its spring.
    After,
}

/// A pressure compensator. Terminals: inlet, outlet, sensed pressure (which passes no flow).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Compensator {
    terminals: [Node; 3],
    seat: Seat,
    setting: Pascals,
    area: SquareMeters,
    fluid: Fluid,
    opening: f64,
    flow: CubicMetersPerSecond,
}

impl Compensator {
    /// One ahead of a spool: from `inlet` to `outlet` (the spool's supply), piloted from the spool's far side, `beyond`,
    /// holding the drop across the spool at `setting`; `area` fully open.
    #[must_use]
    pub fn before([inlet, outlet, beyond]: [Node; 3], setting: Pascals, area: SquareMeters, fluid: Fluid) -> Self {
        let terminals = [inlet, outlet, beyond];
        Self { terminals, seat: Seat::Before, setting, area, fluid, opening: 1.0, flow: CubicMetersPerSecond::ZERO }
    }

    /// One behind a spool: from `inlet` (the spool's outlet) to `outlet` (the load), holding its inlet `setting` above
    /// the bank's highest load, sensed at `load`; `area` fully open.
    #[must_use]
    pub fn after([inlet, outlet, load]: [Node; 3], setting: Pascals, area: SquareMeters, fluid: Fluid) -> Self {
        let terminals = [inlet, outlet, load];
        Self { terminals, seat: Seat::After, setting, area, fluid, opening: 0.0, flow: CubicMetersPerSecond::ZERO }
    }

    /// Its opening, 0 to 1, and its slopes in the potentials of its terminals.
    fn open(&self, v: &[f64]) -> (f64, [f64; 3]) {
        match self.seat {
            Seat::Before => {
                let (o, d) = unit(1.0 - (at(v, 1) - at(v, 2) - self.setting.value()) / POPPET);
                (o, [0.0, -d / POPPET, d / POPPET])
            }
            Seat::After => {
                let (o, d) = unit((at(v, 0) - at(v, 2) - self.setting.value()) / POPPET);
                (o, [d / POPPET, 0.0, -d / POPPET])
            }
        }
    }

    /// Its poppet's opening at the last commit, 0 to 1.
    #[must_use]
    pub fn opening(&self) -> f64 {
        self.opening
    }

    /// The flow from its inlet to its outlet.
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }

    fn law(&self, v: &[f64]) -> (f64, [f64; 3]) {
        let (o, slopes) = self.open(v);
        let full = self.area.value();
        // The orifice law is linear in its area.
        let (q, g) = orifice_flow(1.0, at(v, 0) - at(v, 1), self.fluid.density.value(), VALVE_TRANSITION);
        let a = full * (o + LEAK);
        let [s0, s1, s2] = slopes.map(|s| full * s * q);
        (a * q, [a * g + s0, s1 - a * g, s2])
    }
}

impl Element<f64> for Compensator {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (q, slopes) = self.law(v);
        add(flows, 0, q);
        add(flows, 1, -q);
        for (col, &d) in slopes.iter().enumerate() {
            add(jac, col, d);
            add(jac, 3 + col, -d);
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.opening = self.open(v).0;
        self.flow = CubicMetersPerSecond::new(self.law(v).0);
    }
}
