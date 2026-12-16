//! A fixed-displacement pump on a shaft: it delivers `Q = D ω` less its leakage, and takes from its shaft
//! `T = D Δp / η_hm` while the shaft drives the oil; back-driven by its oil as a motor, it gives its shaft
//! `T = η_hm D Δp` (Merritt, *Hydraulic Control Systems*, 1967, section 3.10; with `D` per radian,
//! `T = D_rev Δp / (2π η_hm)`). The torque is its mechanical port's effort, against the rotation while it pumps.
//! Between the two the switch is smooth (`docs/decisions.md`, §110): see [`Pump::short`].

use kn_units::{CubicMetersPerRadian, CubicMetersPerSecond, NewtonMeters, Pascals};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node, PortKind};

/// The width of the switch between pumping and motoring, as a share of the pump's rated pressure times its rated
/// speed: at its rated pressure the torque goes from motor to pump over about `±(1 − η)` hundredths of its rated
/// speed.
const SWITCH: f64 = 0.01;

/// The least efficiency taken: below about 0.17 the motoring side's smooth switch would make the torque fall as the
/// pressure rises (see [`Pump::short`]); no working pump comes near it.
const LEAST_EFFICIENCY: f64 = 0.2;

/// A fixed-displacement pump. Terminals: inlet, outlet.
#[derive(Clone, Debug)]
pub struct Pump {
    terminals: [Node; 2],
    displacement: CubicMetersPerRadian,
    /// Leakage from outlet to inlet, m³/(s·Pa).
    leakage: f64,
    efficiency: f64,
    /// The width of the switch between pumping and motoring in `Δp ω`, Pa·rad/s ([`SWITCH`]).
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
        let width = SWITCH * (rated.value() * rated_speed).abs();
        Self {
            terminals: [inlet, outlet],
            displacement,
            leakage,
            efficiency: kn_math::det::clamp(efficiency, LEAST_EFFICIENCY, 1.0),
            // A floor far below any rated pressure times speed, so the switch never divides by zero.
            width: if width >= 1.0 { width } else { 1.0 },
            rate: 0.0,
            angle: 0.0,
            flow: CubicMetersPerSecond::ZERO,
            rise: Pascals::ZERO,
        }
    }

    fn delivery(&self, v: &[f64]) -> f64 {
        self.displacement.value() * self.rate - self.leakage * (at(v, 1) - at(v, 0))
    }

    /// The torque it takes from its shaft at pressure rise `rise` and its present rate: `D Δp` times the ratio
    /// `1/η − short` while it pumps (`s = Δp ω ≥ 0`) and `η + short` while its oil drives it (`s < 0`), [`Pump::short`]
    /// written apart so that far from the switch it is `D Δp / η` to the bit.
    fn taken(&self, rise: f64) -> f64 {
        let d = self.displacement.value();
        let s = rise * self.rate;
        let short = self.short(s);
        if s >= 0.0 {
            d * rise / self.efficiency - d * rise * short
        } else {
            d * rise * self.efficiency + d * rise * short
        }
    }

    /// How far the torque's ratio to `D Δp` falls short of its value far from the switch, at `s = Δp ω`:
    /// `k (1 − tanh(|s| / (k w)))`, with `k = 1/η − 1` pumping and `1 − η` motoring and `w` the switch's width.
    ///
    /// So the ratio is `1 + k tanh(s / (k w))` on each side: 1 at `s = 0` (no loss either way), with the slope `1/w`
    /// and no curvature there from both sides (`tanh`'s second derivative is zero at zero), so the torque and its
    /// slopes in rate and pressure are continuous across the switch; it rises with `s`, so the torque never grows
    /// with the rate and the drive line's damping stays `≥ 0`; it is `≥ 1` pumping and `≤ 1` motoring, so the shaft
    /// never gets more than the oil gives (`(ratio − 1) s ≥ 0`); and `s · ratio(s)` rises with `s` while
    /// `1 − 1.2 k > 0` (the least of `tanh y + y sech² y` is −1.1997, at `y = −1.1997`), so the torque rises with the
    /// pressure for `η` above 0.17 ([`LEAST_EFFICIENCY`]).
    fn short(&self, s: f64) -> f64 {
        let eta = self.efficiency;
        let k = if s >= 0.0 { 1.0 / eta - 1.0 } else { 1.0 - eta };
        if k > 0.0 { k * (1.0 - kn_math::det::tanh(s.abs() / (k * self.width))) } else { 0.0 }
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
