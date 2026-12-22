//! A pump on a shaft: it delivers `Q = D ω` less its leakage, and takes from its shaft
//! `T = D Δp / η_hm` while the shaft drives the oil; back-driven by its oil as a motor, it gives its shaft
//! `T = η_hm D Δp` (Merritt, *Hydraulic Control Systems*, 1967, section 3.10; with `D` per radian,
//! `T = D_rev Δp / (2π η_hm)`). The torque is its mechanical port's effort, against the rotation while it pumps.
//! Between the two the switch is smooth (`docs/decisions.md`, §110): see `shaft.rs`, which the motor shares.
//!
//! Its displacement is fixed until [`Pump::set_stroke`] tilts its swash plate: a hydrostatic drive's pump goes over
//! centre, and at a negative stroke, turning the same way, takes its oil in at its outlet and delivers at its inlet
//! (Merritt, section 3.10: the same laws at the displacement the plate's angle leaves). Its leakage, which is the
//! pressure's across fixed gaps, stays; [`Pump::set_wear`] opens them.
//!
//! **Starved.** Mineral oil holds a tenth of its volume of air at the atmosphere's pressure (its Bunsen coefficient, 0.09: Totten, *Handbook
//! of Hydraulic Fluid Technology*, 2nd ed. 2012, ch. 7) and lets it go as the pressure over it falls, which swells as it does: at an
//! absolute inlet pressure `p` each litre brings `0.09 (p_a − p)/p` litres of bubbles that take up the pump's room (Henry's and Boyle's
//! laws, all of it let go by the time it is in the teeth). A pump that [draws](Pump::drawing) so loses 8 % at half an atmosphere, a quarter
//! at a fifth and more than half at a twentieth: behind a blocked strainer it starves instead of pulling a vacuum.

use kn_units::{CubicMetersPerRadian, CubicMetersPerSecond, NewtonMeters, Pascals};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node, PortKind};

use crate::shaft::{self, Film};

/// A standard atmosphere (ISO 2533), and the pressure where an oil's lightest parts boil off, Pa.
const ATMOSPHERE: f64 = 101_325.0;
const VAPOUR: f64 = 2e3;
/// Oil's Bunsen coefficient for air.
const DISSOLVED: f64 = 0.09;

/// A pump. Terminals: inlet, outlet.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Pump {
    terminals: [Node; 2],
    displacement: CubicMetersPerRadian,
    /// Its swash plate's tilt, the share of its displacement it works at: 1 where it is fixed, down to −1 over centre.
    stroke: f64,
    /// Leakage from outlet to inlet, m³/(s·Pa).
    leakage: f64,
    efficiency: f64,
    /// The share of what it draws in that is air.
    #[serde(default)]
    air: f64,
    /// Whether its inlet's pressure decides how full it draws.
    #[serde(default)]
    draws: bool,
    /// Its leakage's gain as its gaps open, in a new one's.
    #[serde(default)]
    opened: f64,
    /// How full it drew at the last commit.
    #[serde(default)]
    full: f64,
    /// The width of the switch between pumping and motoring in `Δp ω`, Pa·rad/s (`shaft.rs`).
    width: f64,
    #[serde(default)]
    film: Film,
    rate: f64,
    angle: f64,
    flow: CubicMetersPerSecond,
    rise: Pascals,
}

impl Pump {
    /// A pump of `displacement`, hydromechanical efficiency `efficiency` (taken between 0.2 and 1) and a leakage
    /// that loses `slip` of its delivery at `rated` pressure and `rated_speed` (rad/s) — a volumetric efficiency of
    /// `1 − slip` there.
    #[must_use]
    pub fn new(
        inlet: Node,
        outlet: Node,
        displacement: CubicMetersPerRadian,
        efficiency: f64,
        slip: f64,
        rated: Pascals,
        rated_speed: f64,
    ) -> Self {
        let leakage = slip * displacement.value() * rated_speed / rated.value();
        Self {
            terminals: [inlet, outlet],
            displacement,
            stroke: 1.0,
            air: 0.0,
            draws: false,
            opened: 0.0,
            full: 1.0,
            leakage,
            efficiency: shaft::efficiency(efficiency),
            width: shaft::width(rated, rated_speed),
            film: Film::new(efficiency, displacement, rated, rated_speed),
            rate: 0.0,
            angle: 0.0,
            flow: CubicMetersPerSecond::ZERO,
            rise: Pascals::ZERO,
        }
    }

    /// Tilts its swash plate to `stroke` of its displacement, −1 to 1.
    pub fn set_stroke(&mut self, stroke: f64) {
        self.stroke = kn_math::det::clamp(stroke, -1.0, 1.0);
    }

    /// Its swash plate's tilt: the share of its displacement it works at.
    #[must_use]
    pub fn stroke(&self) -> f64 {
        self.stroke
    }

    /// Sets the share of what it draws in that is bubbles of air at its inlet's pressure: they take that much of its displacement, and on
    /// their way through are squeezed to next to nothing.
    pub fn set_air(&mut self, share: f64) {
        self.air = kn_math::det::clamp(share, 0.0, 1.0);
    }

    /// The same pump drawing its oil in from its inlet node, and starving as the pressure there falls under the atmosphere's.
    #[must_use]
    pub const fn drawing(mut self) -> Self {
        self.draws = true;
        self
    }

    /// Opens its gaps until they leak `times` what they did new.
    pub fn set_wear(&mut self, times: f64) {
        self.opened = kn_math::det::max(times - 1.0, 0.0);
    }

    /// How full it drew at the last commit: 1 full, less where it starves.
    #[must_use]
    pub const fn full(&self) -> f64 {
        self.full
    }

    /// What it displaces at its stroke and speed, inlet to outlet, bubbles and all.
    fn swept(&self) -> f64 {
        (1.0 - self.air) * self.stroke * self.displacement.value() * self.rate
    }

    fn leaks(&self) -> f64 {
        self.leakage * self.film.leaks() * (1.0 + self.opened)
    }

    /// How full it draws at potentials `v`, and that against its inlet's pressure.
    fn filling(&self, v: &[f64]) -> (f64, f64) {
        let inlet = at(v, 0);
        if !self.draws || inlet >= 0.0 || self.swept() <= 0.0 {
            return (1.0, 0.0);
        }
        let over = kn_math::det::max(ATMOSPHERE - VAPOUR + inlet, 10.0);
        let full = 1.0 / (1.0 - DISSOLVED * inlet / over);
        let slope = if over > 10.0 { DISSOLVED * (over - inlet) / (over * over) } else { DISSOLVED / over };
        (full, full * full * slope)
    }

    fn delivery(&self, v: &[f64]) -> f64 {
        self.filling(v).0 * self.swept() - self.leaks() * (at(v, 1) - at(v, 0))
    }

    /// The torque it takes from its shaft at pressure rise `rise` (outlet over inlet) and its present rate, `full` of oil: what is bubbles pushes back
    /// only as they are squeezed, at the outlet's end of a turn.
    fn taken(&self, rise: f64, full: f64) -> f64 {
        // Over centre the rotation pushes the oil the other way, so the pressure it raises is the other way about.
        let rise = if self.stroke < 0.0 { -rise } else { rise };
        let displacement = full * self.stroke.abs() * self.displacement.value();
        shaft::taken(self.efficiency, self.width, displacement, rise, self.rate) + self.film.drags(self.rate)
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

    /// The torque it takes from its shaft (negative where its oil drives the shaft), at the last commit.
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.taken(self.rise.value(), self.full))
    }

    /// Its shaft angle (the multibody solver's), for drawing its rotor.
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.angle
    }
}

impl Element<f64> for Pump {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn set_viscosity(&mut self, ratio: f64) {
        self.film.set(ratio);
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let q = self.delivery(v);
        add(flows, 0, q);
        add(flows, 1, -q);
        // ∂q/∂p_in = +leak and what it draws the fuller, ∂q/∂p_out = −leak.
        let (leaks, draws) = (self.leaks(), self.filling(v).1 * self.swept());
        add(jac, 0, leaks + draws);
        add(jac, 1, -leaks);
        add(jac, 2, -leaks - draws);
        add(jac, 3, leaks);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = CubicMetersPerSecond::new(self.delivery(v));
        self.rise = Pascals::new(at(v, 1) - at(v, 0));
        self.full = self.filling(v).0;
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
        -self.taken(at(v, 1) - at(v, 0), self.filling(v).0)
    }
}
