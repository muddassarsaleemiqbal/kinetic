//! An over-centre variable-displacement axial-piston unit, pump or motor by the way power flows through it: what a
//! closed-loop hydrostatic transmission is made of (`machines-drivetrain.md` §4.5; Merritt, *Hydraulic Control
//! Systems*, 1967, section 3.10; Manring, *Hydraulic Control Systems*, 2005, ch. 7).
//!
//! Its swash plate stands at a share `s` of full stroke, −1 to 1. Turned at `ω` it moves `s D ω` from its first port to
//! its second, less its leak past the pistons, and the pressure across it turns its shaft with `s D Δp`: tilted past
//! centre, the same shaft drives the oil the other way.
//!
//! **Its friction does not go with its stroke.** Wilson's loss model, which the published efficiency maps of piston
//! units are fitted by (McCandlish & Dorey, "The mathematical modelling of hydrostatic pumps and motors", *Proc. IMechE
//! B* 198, 1984; Manring, section 7.3), takes the pistons' and slippers' dry friction as `C_f D |Δp|` and the oil's
//! shearing as `C_v μ D ω`, both on the **full** displacement, so a pump at a quarter stroke loses four times the share
//! of its power that it loses at full, and a pump at none still drags. Of the rated loss, `1/η − 1` of `D Δp`, two
//! thirds are taken as the first and a third as the second at the rated point (this crate's choice).
//!
//! **The plate is moved by its servo**, at no more than a full stroke in the time its orifice gives it.

use kn_units::{CubicMetersPerRadian, CubicMetersPerSecond, NewtonMeters, Pascals, Seconds};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node, PortKind};

use crate::shaft::{self, Film, SHEARED};

/// The rate over which its dry friction turns from one way to the other, as a share of its rated speed.
const TURNS: f64 = 1e-3;

/// What a swash-plate unit is.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SwashSpec {
    /// Its displacement at full stroke.
    pub displacement: CubicMetersPerRadian,
    /// Its hydromechanical efficiency at full stroke, at its rated pressure and speed.
    pub efficiency: f64,
    /// The share of its full delivery it leaks from port to port there.
    pub slip: f64,
    /// Its rated pressure.
    pub rated: Pascals,
    /// Its rated speed, rad/s.
    pub rated_speed: f64,
    /// The time its servo takes over a full stroke from centre; none, and the plate goes where it is told at once.
    pub swing: Seconds,
}

/// An over-centre unit. Terminals: the port it draws from and the one it delivers to, turning forward at a stroke over
/// centre's forward side.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SwashUnit {
    terminals: [Node; 2],
    displacement: f64,
    leakage: f64,
    /// Its dry friction, a share of `D |Δp|`, and its viscous one, N·m·s/rad.
    dry: f64,
    viscous: f64,
    turns: f64,
    #[serde(default)]
    film: Film,
    swing: f64,
    asked: f64,
    stroke: f64,
    rate: f64,
    angle: f64,
    flow: f64,
    rise: f64,
}

impl SwashUnit {
    /// The unit `spec` drawing from `from` and delivering to `to`, its plate centred.
    #[must_use]
    pub fn new(from: Node, to: Node, spec: &SwashSpec) -> Self {
        let (d, p, w) = (spec.displacement.value(), spec.rated.value(), spec.rated_speed.abs());
        let lost = 1.0 / shaft::efficiency(spec.efficiency) - 1.0;
        let per = |x: f64, y: f64| if y > 0.0 && (x / y).is_finite() { x / y } else { 0.0 };
        Self {
            terminals: [from, to],
            displacement: d,
            leakage: per(kn_math::det::clamp(spec.slip, 0.0, 1.0) * d * w, p),
            dry: (1.0 - SHEARED) * lost,
            viscous: per(SHEARED * lost * d * p, w),
            film: Film::new(spec.efficiency, spec.displacement, spec.rated, spec.rated_speed),
            turns: kn_math::det::max(TURNS * w, 1e-6),
            swing: spec.swing.value(),
            asked: 0.0,
            stroke: 0.0,
            rate: 0.0,
            angle: 0.0,
            flow: 0.0,
            rise: 0.0,
        }
    }

    /// The same with its plate already standing at `stroke`: a fixed motor is one at 1 that nobody moves.
    #[must_use]
    pub fn at_stroke(mut self, stroke: f64) -> Self {
        self.ask(stroke);
        self.stroke = self.asked;
        self
    }

    /// Asks its servo for a share of full stroke, −1 to 1; it goes there at its own rate.
    pub fn ask(&mut self, stroke: f64) {
        if stroke.is_finite() {
            self.asked = stroke.clamp(-1.0, 1.0);
        }
    }

    /// Where its plate stands, a share of full stroke.
    #[must_use]
    pub const fn stroke(&self) -> f64 {
        self.stroke
    }

    fn leaks(&self) -> f64 {
        self.leakage * self.film.leaks()
    }

    /// The flow it moves from its first port to its second at port pressures `v`.
    fn moved(&self, v: &[f64]) -> f64 {
        self.stroke * self.displacement * self.rate - self.leaks() * (at(v, 1) - at(v, 0))
    }

    /// The torque it takes from its shaft raising the oil by `rise`.
    fn taken(&self, rise: f64) -> f64 {
        let drag = self.dry * self.displacement * rise.abs() * kn_math::det::tanh(self.rate / self.turns);
        self.stroke * self.displacement * rise + drag + self.viscous * self.rate + self.film.drags(self.rate)
    }

    /// The flow from its first port to its second.
    #[must_use]
    pub const fn flow(&self) -> CubicMetersPerSecond {
        CubicMetersPerSecond::new(self.flow)
    }

    /// The pressure of its second port over its first.
    #[must_use]
    pub const fn rise(&self) -> Pascals {
        Pascals::new(self.rise)
    }

    /// The torque it takes from its shaft; negative where its oil drives the shaft.
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.taken(self.rise))
    }

    /// The power it turns to heat, W: what its shaft gives it less what its oil carries off.
    #[must_use]
    pub fn heat(&self) -> f64 {
        self.taken(self.rise) * self.rate - self.flow * self.rise
    }

    /// Its shaft's angle (the multibody solver's), for drawing its barrel.
    #[must_use]
    pub const fn angle(&self) -> f64 {
        self.angle
    }
}

impl Element<f64> for SwashUnit {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn set_viscosity(&mut self, ratio: f64) {
        self.film.set(ratio);
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let q = self.moved(v);
        add(flows, 0, q);
        add(flows, 1, -q);
        let leaks = self.leaks();
        add(jac, 0, leaks);
        add(jac, 1, -leaks);
        add(jac, 2, -leaks);
        add(jac, 3, leaks);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.flow = self.moved(v);
        self.rise = at(v, 1) - at(v, 0);
        let most = if self.swing > 0.0 { ctx.dt.value() / self.swing } else { 2.0 };
        self.stroke += (self.asked - self.stroke).clamp(-most, most);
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

    fn effort(&self, _: &Ctx, v: &[f64]) -> f64 {
        -self.taken(at(v, 1) - at(v, 0))
    }
}
