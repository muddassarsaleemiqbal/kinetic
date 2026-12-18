//! A cross-flow heat exchanger between a liquid and air, both unmixed (a radiator, an oil cooler, an intercooler), by
//! the effectiveness–NTU method (Incropera & DeWitt, *Fundamentals of Heat and Mass Transfer*, 7th ed., 2011,
//! §11.4, eq. 11.32; Kays & London, *Compact Heat Exchangers*, 3rd ed., 1984).
//!
//! With `C = ṁ c_p` on each side, `C_min`, `C_r = C_min / C_max` and `NTU = UA / C_min`:
//!
//! ```text
//! ε = 1 − exp[(1/C_r) NTU^0.22 (exp(−C_r NTU^0.78) − 1)]        (C_r → 0: 1 − exp(−NTU))
//! Q = ε C_min (T_liquid,in − T_air,in)
//! ```
//!
//! The liquid side is two heat nodes, its inlet and its outlet: the element carries the liquid's heat from the one to
//! the other as [`crate::Transport`] does (upwind, `ṁ c_p T` of the inlet), less `Q`, so in a coolant loop it takes the
//! place of the transport through the radiator. The air side is not in the network: the caller (the duct) sets its
//! mass flow and inlet temperature each step, and reads back the air's outlet temperature for the next core
//! downstream. `ε` is frozen over a step at the flows set, so the element is linear in the temperatures.

use kn_math::det;
use kn_units::{JoulesPerKilogramKelvin, Kelvin, KilogramsPerSecond, Watts, WattsPerKelvin};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};

/// A liquid-to-air cross-flow exchanger, both fluids unmixed.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct CrossFlowExchanger {
    terminals: [Node; 2],
    liquid_heat: JoulesPerKilogramKelvin,
    air_heat: JoulesPerKilogramKelvin,
    /// The liquid's mass flow from the first node to the second (negative: the other way), set each step from the
    /// fluid network.
    pub liquid_flow: KilogramsPerSecond,
    /// The air's mass flow through the core, set each step by the duct.
    pub air_flow: KilogramsPerSecond,
    /// The air's temperature entering the core.
    pub air_in: Kelvin,
    /// The core's conductance, `UA`; fouling or the flows change it.
    pub ua: WattsPerKelvin,
    heat: Watts,
    air_out: Kelvin,
}

impl CrossFlowExchanger {
    /// A core of `ua` carrying a liquid of `liquid_heat` from `inlet` to `outlet`, cooled by air of `air_heat`; no
    /// flow on either side yet, the air at the standard ambient.
    #[must_use]
    pub fn new(
        inlet: Node,
        outlet: Node,
        ua: WattsPerKelvin,
        liquid_heat: JoulesPerKilogramKelvin,
        air_heat: JoulesPerKilogramKelvin,
    ) -> Self {
        Self {
            terminals: [inlet, outlet],
            liquid_heat,
            air_heat,
            liquid_flow: KilogramsPerSecond::ZERO,
            air_flow: KilogramsPerSecond::ZERO,
            air_in: Kelvin::STANDARD_AMBIENT,
            ua,
            heat: Watts::ZERO,
            air_out: Kelvin::STANDARD_AMBIENT,
        }
    }

    /// The heat it gave the air over the last step (negative: took from it).
    #[must_use]
    pub fn heat(&self) -> Watts {
        self.heat
    }

    /// The air's temperature leaving the core, `T_air,in + Q / C_air`.
    #[must_use]
    pub fn air_out(&self) -> Kelvin {
        self.air_out
    }

    /// The liquid's capacity rate and `ε C_min`, the conductance from the liquid's inlet temperature to the air's.
    fn rates(&self) -> (f64, f64) {
        let liquid = self.liquid_flow.value().abs() * self.liquid_heat.value();
        let air = det::max(self.air_flow.value(), 0.0) * self.air_heat.value();
        let (low, high) = (det::min(liquid, air), det::max(liquid, air));
        (liquid, effectiveness(low, high, self.ua.value()) * low)
    }

    /// Which terminal the liquid enters by.
    fn upstream(&self) -> (usize, usize) {
        if self.liquid_flow.value() >= 0.0 { (0, 1) } else { (1, 0) }
    }
}

/// Unmixed–unmixed cross-flow effectiveness for capacity rates `low ≤ high` and conductance `ua` (eq. 11.32): 0 when
/// `low` or `ua` is not positive. Public for a caller that lumps a core outside a network (`kn-stress`'s AW4).
#[must_use]
pub fn effectiveness(low: f64, high: f64, ua: f64) -> f64 {
    if low <= 0.0 || ua <= 0.0 {
        return 0.0;
    }
    let ntu = ua / low;
    let ratio = low / high;
    if ratio < 1e-9 {
        return 1.0 - det::exp(-ntu);
    }
    1.0 - det::exp(det::pow(ntu, 0.22) / ratio * (det::exp(-ratio * det::pow(ntu, 0.78)) - 1.0))
}

impl Element<f64> for CrossFlowExchanger {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (liquid, k) = self.rates();
        let (up, down) = self.upstream();
        // The liquid leaves its inlet carrying `C T_in` and arrives carrying that less `Q = k (T_in − T_air)`.
        let air = self.air_in.value();
        add(flows, up, liquid * at(v, up));
        add(flows, down, -(liquid - k) * at(v, up) - k * air);
        add(jac, up * 2 + up, liquid);
        add(jac, down * 2 + up, -(liquid - k));
    }

    // Its commit is a function of its potentials alone (exact latency).
    fn steady(&self) -> bool {
        true
    }
    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let (_, k) = self.rates();
        let (up, _) = self.upstream();
        let q = k * (at(v, up) - self.air_in.value());
        self.heat = Watts::new(q);
        let air = self.air_flow.value() * self.air_heat.value();
        let rise = if air > 0.0 { q / air } else { 0.0 };
        self.air_out = Kelvin::new(self.air_in.value() + rise).unwrap_or(self.air_in);
    }
}

#[cfg(test)]
mod tests;
