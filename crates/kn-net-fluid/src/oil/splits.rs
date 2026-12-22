//! What the valves here share: an opening held to its ends, a stamp of a land whose opening its pilots move, and a poppet's
//! travel over a step.

use kn_net_core::stamp::{add, at};

use crate::Fluid;
use crate::orifice::{VALVE_TRANSITION, orifice_flow};

/// The leak past a shut land, as a share of its full area.
pub(super) const LEAK: f64 = 1e-3;

/// `x` held to 0 to 1, and its slope.
pub(super) fn unit(x: f64) -> (f64, f64) {
    if x <= 0.0 {
        (0.0, 0.0)
    } else if x >= 1.0 {
        (1.0, 0.0)
    } else {
        (x, 1.0)
    }
}

/// The flow through a land of `area`, m², fully open, `open` of it open, from pressure `from` to `to`; its slope in the drop, and
/// its slope in the opening.
pub(super) fn land(area: f64, open: f64, from: f64, to: f64, fluid: &Fluid) -> (f64, f64, f64) {
    // The orifice law is linear in its area.
    let (q, g) = orifice_flow(1.0, from - to, fluid.density.value(), VALVE_TRANSITION);
    let a = area * (open + LEAK);
    (a * q, a * g, area * q)
}

/// Stamps a land from terminal `p` to `q` of an `n`-terminal element: its flow, its slope in its drop, and the slopes of its flow
/// in the terminals that move its opening.
pub(super) fn stamp(
    flows: &mut [f64],
    jac: &mut [f64],
    n: usize,
    (p, q): (usize, usize),
    (flow, slope): (f64, f64),
    moved: &[(usize, f64)],
) {
    kn_net_core::stamp::between(flows, jac, n, (p, q), flow, slope);
    for &(col, d) in moved {
        add(jac, p * n + col, d);
        add(jac, q * n + col, -d);
    }
}

/// Where a poppet or spool that is at `now` gets toward `wanted` in `dt` seconds at a full stroke in `stroke` seconds.
pub(super) fn travel(now: f64, wanted: f64, dt: f64, stroke: f64) -> f64 {
    let most = dt / stroke;
    now + kn_math::det::clamp(wanted - now, -most, most)
}

/// The drop from terminal `p` to `q`.
pub(super) fn drop(v: &[f64], p: usize, q: usize) -> f64 {
    at(v, p) - at(v, q)
}
