//! A DC-DC converter (a chopper) with a duty ratio set by its controller: an ideal ratio `d` behind its output
//! resistance, taking from its input the power it gives (Mohan, Undeland & Robbins, *Power Electronics*, 3rd ed.,
//! ch. 7, the averaged model of a buck converter in continuous conduction).
//!
//! `i_out = (d v_in − v_out) / R`, `i_in = d i_out`: a reciprocal two-port, so its stamp keeps the matrix symmetric.

use kn_units::{Amps, Ohms};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};

/// A chopper: terminals input +, input −, output +, output −.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Chopper {
    terminals: [Node; 4],
    duty: f64,
    resistance: Ohms,
    output: Amps,
}

impl Chopper {
    /// A chopper at zero duty with its output resistance.
    #[must_use]
    pub fn new(input: [Node; 2], output: [Node; 2], resistance: Ohms) -> Self {
        let [a, b] = input;
        let [c, d] = output;
        Self { terminals: [a, b, c, d], duty: 0.0, resistance, output: Amps::ZERO }
    }

    /// Sets the duty ratio, limited to 0..1.
    pub fn set_duty(&mut self, duty: f64) {
        self.duty = if duty.is_finite() { kn_math::det::max(kn_math::det::min(duty, 1.0), 0.0) } else { 0.0 };
    }

    /// The duty ratio.
    #[must_use]
    pub fn duty(&self) -> f64 {
        self.duty
    }

    /// The output current.
    #[must_use]
    pub fn output_current(&self) -> Amps {
        self.output
    }
}

impl Element<f64> for Chopper {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (d, y) = (self.duty, 1.0 / self.resistance.value());
        let i = y * (d * (at(v, 0) - at(v, 1)) - (at(v, 2) - at(v, 3)));
        // Into the element: d·i at input +, −i at output + (it leaves there into the load).
        let rows = [d * i, -d * i, -i, i];
        let grad = [d * y, -d * y, -y, y];
        let sign = [d, -d, -1.0, 1.0];
        for (r, (&f, &s)) in rows.iter().zip(&sign).enumerate() {
            add(flows, r, f);
            for (c, &gc) in grad.iter().enumerate() {
                add(jac, r * 4 + c, s * gc);
            }
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        let y = 1.0 / self.resistance.value();
        self.output = Amps::new(y * (self.duty * (at(v, 0) - at(v, 1)) - (at(v, 2) - at(v, 3))));
    }
}
