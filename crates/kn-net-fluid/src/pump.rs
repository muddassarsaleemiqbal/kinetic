//! A pump on a shaft: it delivers `Q = D ω` less its leakage, and takes from its shaft
//! `T = D Δp / η_hm` while the shaft drives the oil; back-driven by its oil as a motor, it gives its shaft
//! `T = η_hm D Δp` (Merritt, *Hydraulic Control Systems*, 1967, section 3.10; with `D` per radian,
//! `T = D_rev Δp / (2π η_hm)`). The torque is its mechanical port's effort, against the rotation while it pumps.
//! Between the two the switch is smooth (`docs/decisions.md`, §110): see `shaft.rs`, which the motor shares.
//!
//! Its displacement is fixed until [`Pump::set_stroke`] tilts its swash plate: a hydrostatic drive's pump goes over
//! centre, and at a negative stroke, turning the same way, takes its oil in at its outlet and delivers at its inlet
//! (Merritt, section 3.10: the same laws at the displacement the plate's angle leaves). Its leakage, which is the
//! pressure's across fixed gaps, stays.

use kn_units::{CubicMetersPerRadian, CubicMetersPerSecond, NewtonMeters, Pascals};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node, PortKind};

use crate::shaft;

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
    /// The width of the switch between pumping and motoring in `Δp ω`, Pa·rad/s (`shaft.rs`).
    width: f64,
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
            leakage,
            efficiency: shaft::efficiency(efficiency),
            width: shaft::width(rated, rated_speed),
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

    fn delivery(&self, v: &[f64]) -> f64 {
        (1.0 - self.air) * self.stroke * self.displacement.value() * self.rate - self.leakage * (at(v, 1) - at(v, 0))
    }

    /// The torque it takes from its shaft at pressure rise `rise` (outlet over inlet) and its present rate.
    fn taken(&self, rise: f64) -> f64 {
        // Over centre the rotation pushes the oil the other way, so the pressure it raises is the other way about.
        let rise = if self.stroke < 0.0 { -rise } else { rise };
        let displacement = self.stroke.abs() * self.displacement.value();
        shaft::taken(self.efficiency, self.width, displacement, rise, self.rate)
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
        NewtonMeters::new(self.taken(self.rise.value()))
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

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let q = self.delivery(v);
        add(flows, 0, q);
        add(flows, 1, -q);
        // ∂q/∂p_in = +leak, ∂q/∂p_out = −leak.
        add(jac, 0, self.leakage);
        add(jac, 1, -self.leakage);
        add(jac, 2, -self.leakage);
        add(jac, 3, self.leakage);
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = CubicMetersPerSecond::new(self.delivery(v));
        self.rise = Pascals::new(at(v, 1) - at(v, 0));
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
