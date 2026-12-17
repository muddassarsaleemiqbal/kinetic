//! The gas-exchange part of a cycle's work table: blowdown from the EVO pressure to the exhaust manifold's by BDC,
//! then the exhaust stroke at the exhaust pressure and the intake stroke at the intake pressure (a four-stroke), or
//! scavenging at the intake pressure (a two-stroke). The pumping work `∮ p dV` over these strokes is the PMEP's
//! (Heywood 2018, §5.4).

use core::f64::consts::PI;

use super::table::{EVO, POINTS, Table};
use crate::spec::Cycle;

/// Fills `p` and `work` from EVO to the next IVC, with the exhaust at `p_exhaust` and the intake at `p_intake`.
pub fn exchange(table: &Table, cycle: Cycle, p_exhaust: f64, p_intake: f64, p: &mut [f64], work: &mut [f64]) {
    let p_evo = p.get(EVO).copied().unwrap_or(p_exhaust);
    let theta_evo = table.theta.get(EVO).copied().unwrap_or(PI);
    let until = table.exhaust_until(cycle);
    for i in EVO + 1..POINTS {
        let get = |v: &[f64], j: usize| v.get(j).copied().unwrap_or(0.0);
        let (th0, th1) = (get(&table.theta, i - 1), get(&table.theta, i));
        let (v0, v1) = (get(&table.volume, i - 1), get(&table.volume, i));
        let (p0, w0) = (get(p, i - 1), get(work, i - 1));
        let (pressure, w) = if th1 <= PI + 1e-12 {
            // Blowdown: the pressure falls linearly in angle; trapezoidal work.
            let p1 = p_evo + (p_exhaust - p_evo) * (th1 - theta_evo) / (PI - theta_evo);
            (p1, 0.5 * (p0 + p1) * (v1 - v0))
        } else {
            let mid = 0.5 * (th0 + th1);
            let stroke = if mid < until { p_exhaust } else { p_intake };
            (stroke, stroke * (v1 - v0))
        };
        if let Some(slot) = p.get_mut(i) {
            *slot = pressure;
        }
        if let Some(slot) = work.get_mut(i) {
            *slot = w0 + w;
        }
    }
}
