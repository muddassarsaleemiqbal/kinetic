//! A three-phase transformer, vector group Dyn11 (the usual distribution transformer), as three single-phase
//! units: unit `k` has its high-voltage winding between lines `k` and `k + 1` (delta) and its low-voltage winding
//! from phase `k` to the neutral (star), so the low side leads by 30° (IEC 60076-1, clause 7 and annex D).
//!
//! Each unit is an ideal ratio with its short-circuit impedance on the low side, from the rated short-circuit
//! voltage `u_k` and its resistive part `u_R` (IEC 60909-0, equations 7 to 9): `Z = u_k U² / S`, `R = u_R U² / S`,
//! `X = √(Z² − R²)`. The magnetising branch is left out (it draws about 1 % of rated current).
//!
//! A unit between winding 1 (`p₁`, `q₁`) and winding 2 (`p₂`, `q₂`) with ratio `n` and admittance `y` on side 2
//! carries `i = y (v₁/n − v₂)` out of `p₂` and `i/n` into `p₁`: a reciprocal stamp.

use kn_math::Complex;
use kn_units::{Amps, VoltAmperes, Volts};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};

/// A Dyn11 transformer. Terminals: high side A, B, C; low side a, b, c, n.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Transformer {
    terminals: [Node; 7],
    ratio: f64,
    resistance: f64,
    /// Leakage inductance on the low side, H, from the reactance at `rated_omega`.
    inductance: f64,
    currents: [Complex; 3],
}

impl Transformer {
    /// A Dyn11 transformer rated `rating`, `high` and `low` line voltages, short-circuit voltage `uk` and its
    /// resistive part `ur` (fractions), at the rated electrical frequency `rated_omega` (rad/s).
    #[must_use]
    pub fn dyn11(
        terminals: [Node; 7],
        rating: VoltAmperes,
        high: Volts,
        low: Volts,
        uk: f64,
        ur: f64,
        rated_omega: f64,
    ) -> Self {
        let z_base = low.value() * low.value() / rating.value();
        let (z, r) = (uk * z_base, ur * z_base);
        let x = libm::sqrt(kn_math::det::max(z * z - r * r, 0.0));
        Self {
            terminals,
            ratio: high.value() / (low.value() / libm::sqrt(3.0)),
            resistance: r,
            inductance: x / rated_omega,
            currents: [Complex::ZERO; 3],
        }
    }

    fn admittance(&self, ctx: &Ctx) -> Complex {
        Complex::ONE / Complex::new(self.resistance, ctx.omega.value() * self.inductance)
    }

    /// The low side's phase currents (RMS).
    #[must_use]
    pub fn currents(&self) -> [Amps; 3] {
        self.currents.map(|c| Amps::new(c.abs()))
    }

    /// The low side's phase current phasors (out of a, b, c).
    #[must_use]
    pub fn phasors(&self) -> [Complex; 3] {
        self.currents
    }

    /// Unit `k`'s terminal indices: (p₁, q₁, p₂, q₂).
    const fn unit(k: usize) -> [usize; 4] {
        [k, (k + 1) % 3, 3 + k, 6]
    }
}

impl Element<Complex> for Transformer {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, ctx: &Ctx, v: &[Complex], flows: &mut [Complex], jac: &mut [Complex]) {
        let (y, inv_n) = (self.admittance(ctx), 1.0 / self.ratio);
        for k in 0..3 {
            let t = Self::unit(k);
            let [p1, q1, p2, q2] = t;
            let i = y * ((at(v, p1) - at(v, q1)).scale(inv_n) - (at(v, p2) - at(v, q2)));
            // Into the element: i/n at p₁, −i/n at q₁, −i at p₂, +i at q₂.
            let weights = [inv_n, -inv_n, -1.0, 1.0];
            // ∂i/∂v = y · (1/n, −1/n, −1, 1) over (p₁, q₁, p₂, q₂).
            for (r, &wr) in t.iter().zip(&weights) {
                add(flows, *r, i.scale(wr));
                for (c, &wc) in t.iter().zip(&weights) {
                    add(jac, r * 7 + c, y.scale(wr * wc));
                }
            }
        }
    }

    // Its commit is a function of its potentials and the step alone (exact latency).
    fn steady(&self) -> bool {
        true
    }

    fn commit(&mut self, ctx: &Ctx, v: &[Complex]) {
        let (y, inv_n) = (self.admittance(ctx), 1.0 / self.ratio);
        for k in 0..3 {
            let [p1, q1, p2, q2] = Self::unit(k);
            if let Some(c) = self.currents.get_mut(k) {
                *c = y * ((at(v, p1) - at(v, q1)).scale(inv_n) - (at(v, p2) - at(v, q2)));
            }
        }
    }
}
