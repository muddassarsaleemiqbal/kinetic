//! A pack's heat: each cell a lumped heat capacity, joined to its neighbours in a row by a conductance and to the
//! coolant (a cold plate, or the air) by another, stepped by backward Euler as one tridiagonal solve (the Thomas
//! algorithm; Conte & de Boor, *Elementary Numerical Analysis*, 3rd ed., 1980, §4.8). Unconditionally stable, so a
//! runaway cell's hundreds of watts never ring.
//!
//! The pack keeps its own row of cells here rather than in `kn-net-heat`, which its layer cannot reach (`machines`
//! does not use `networks`); the heat it hands the coolant is a number for `kn-couple-machines` to put on a network
//! node (plan 1.19; `docs/decisions.md` §186). A fire barrier between cells is a smaller neighbour conductance.

use kn_units::{JoulesPerKelvin, Kelvin, WattsPerKelvin};

/// How a pack's cells hold and pass heat.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Thermal {
    /// Each cell's heat capacity.
    pub heat_capacity: JoulesPerKelvin,
    /// The conductance between neighbouring cells (a fire barrier makes it small).
    pub adjacent: WattsPerKelvin,
    /// Each cell's conductance to the coolant.
    pub cooling: WattsPerKelvin,
    /// The coolant's temperature.
    pub coolant: Kelvin,
}

impl Thermal {
    /// Steps the cells' temperatures `t` (K) over `dt` seconds with the heats `q` (W) they made, in place, using
    /// `scratch` (resized as needed); returns the heat given to the coolant, W.
    pub fn step(&self, t: &mut [f64], q: &[f64], dt: f64, scratch: &mut Vec<(f64, f64)>) -> f64 {
        let (c, g, h, tc) =
            (self.heat_capacity.value() / dt, self.adjacent.value(), self.cooling.value(), self.coolant.value());
        let n = t.len();
        scratch.clear();
        // Forward sweep: each row `−g T_{i−1} + b T_i − g T_{i+1} = c T_i⁰ + q_i + h T_c`.
        let mut prev = (0.0, 0.0);
        for (i, (&ti, &qi)) in t.iter().zip(q).enumerate() {
            let left = if i > 0 { g } else { 0.0 };
            let right = if i + 1 < n { g } else { 0.0 };
            let b = c + h + left + right;
            let d = c * ti + qi + h * tc;
            let denom = b - left * prev.0;
            let cp = right / denom;
            let dp = (d + left * prev.1) / denom;
            scratch.push((cp, dp));
            prev = (cp, dp);
        }
        // Back substitution: `T_i = d'_i + c'_i T_{i+1}` (the off-diagonal is −g, so the signs are positive).
        let mut next = 0.0;
        let mut out = 0.0;
        for (ti, &(cp, dp)) in t.iter_mut().zip(scratch.iter()).rev() {
            next = dp + cp * next;
            *ti = next;
            out += h * (next - tc);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two cells, one made to give 10 W: by hand, at steady state the hot one stands `q (g + h) / (h (2g + h))` above
    /// the coolant and its neighbour `q g / (h (2g + h))`; all 10 W leave through the coolant.
    #[test]
    fn a_row_settles_to_its_conductances() {
        let th = Thermal {
            heat_capacity: JoulesPerKelvin::new(100.0),
            adjacent: WattsPerKelvin::new(2.0),
            cooling: WattsPerKelvin::new(0.5),
            coolant: Kelvin::new(300.0).unwrap(),
        };
        let mut t = vec![300.0, 300.0];
        let mut s = Vec::new();
        let mut out = 0.0;
        for _ in 0..100_000 {
            out = th.step(&mut t, &[10.0, 0.0], 1.0, &mut s);
        }
        let (q, g, h) = (10.0, 2.0, 0.5);
        assert!((t[0] - 300.0 - q * (g + h) / (h * (2.0 * g + h))).abs() < 1e-9);
        assert!((t[1] - 300.0 - q * g / (h * (2.0 * g + h))).abs() < 1e-9);
        assert!((out - 10.0).abs() < 1e-9);
    }
}
