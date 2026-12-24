//! A copper cable: its resistance rises with its conductor's temperature, and its I²R heat goes into a heat node.
//!
//! Annealed copper: 1.7241e-8 Ω·m at 20 °C (IEC 60028) with a temperature coefficient of 0.00393 /K. The conductor's
//! temperature is the potential of its heat node (a `kn-net-heat` node with the conductor's heat capacity and its
//! loss to the air), read at the last commit; its heat is the last step's I²R. Both lag by one step, far shorter
//! than any conductor's thermal time constant.

use kn_units::{Amps, Kelvin, Meters, Ohms, SquareMeters, Watts};

use kn_net_core::stamp::{at, conductance, line, whole};
use kn_net_core::{Branch, Ctx, Element, Line, Node};

/// Copper's resistivity at 20 °C, Ω·m (IEC 60028).
const RHO_20: f64 = 1.7241e-8;
/// Copper's temperature coefficient of resistance at 20 °C, 1/K.
const ALPHA: f64 = 0.003_93;

/// A copper conductor between two electrical nodes, heating a heat node.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Cable {
    /// Electrical ends, then the heat node.
    terminals: [Node; 3],
    r20: f64,
    area: SquareMeters,
    temperature: f64,
    current: Amps,
    heat: Watts,
}

impl Cable {
    /// A copper conductor of `length` and cross-section `area` between `a` and `b`, heating `heat`.
    #[must_use]
    pub fn copper(a: Node, b: Node, heat: Node, length: Meters, area: SquareMeters) -> Self {
        Self {
            terminals: [a, b, heat],
            r20: RHO_20 * length.value() / area.value(),
            area,
            temperature: Kelvin::STANDARD_AMBIENT.value(),
            current: Amps::ZERO,
            heat: Watts::ZERO,
        }
    }

    /// Its resistance at its conductor's temperature.
    #[must_use]
    pub fn resistance(&self) -> Ohms {
        Ohms::new(self.r20 * (1.0 + ALPHA * (self.temperature - 293.15)))
    }

    /// The current from its first end to its second.
    #[must_use]
    pub fn current(&self) -> Amps {
        self.current
    }

    /// The current density, A/mm².
    #[must_use]
    pub fn density(&self) -> f64 {
        self.current.value() / self.area.to_square_millimeters()
    }

    /// The heat it gives its heat node.
    #[must_use]
    pub fn heat(&self) -> Watts {
        self.heat
    }

    /// Its conductor's temperature.
    #[must_use]
    pub fn temperature(&self) -> Kelvin {
        Kelvin::new(self.temperature).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }
}

impl Element<f64> for Cable {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    // Its conductor and its heat terminal: the heat is the last step's, its resistance the last commit's temperature's.
    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1), Branch::Shunt(2)]
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        whole(self, ctx, v, flows, jac);
    }

    fn lines(&self, _: &Ctx, v: &[f64], lines: &mut [Line<f64>; 2]) -> bool {
        // Heat into the heat node is a flow out of the element there.
        *lines = [conductance(v, (0, 1), 1.0 / self.resistance().value()), line(-self.heat.value(), 0.0)];
        true
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let dv = at(v, 0) - at(v, 1);
        if dv == 0.0 {
            self.current = Amps::ZERO;
            self.heat = Watts::ZERO;
        } else {
            let r = self.resistance().value();
            let i = dv / r;
            self.current = Amps::new(i);
            self.heat = Watts::new(i * i * r);
        }
        let t = at(v, 2);
        if t.is_finite() && t > 0.0 {
            self.temperature = t;
        }
    }
}
