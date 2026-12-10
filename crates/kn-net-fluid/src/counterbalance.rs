//! A counterbalance valve: the load-holding valve mounted on a cylinder's or a winch motor's port.
//!
//! It has a valve port V (toward the directional valve), a load port L (on the actuator) and a pilot port X (the
//! opposite line). Oil flows freely from V into the actuator through its check. Out of the actuator it is held by a
//! poppet seated against a spring, which opens only when the load's pressure and the pilot's together pass its
//! setting, `p_L + R p_X ≥ p_set`, `R` its pilot ratio; the poppet's opening then grows with the excess and meters the
//! outflow as an orifice. So a load is held leak-free with the directional valve centred or a hose burst, and is
//! lowered under control only while the other line is pressurised to drive it down (Manring, *Hydraulic Control
//! Systems*, 2005, section 6.6; Sun Hydraulics, *Counterbalance Valves*, technical tips; the setting is usually 1.3
//! times the highest load pressure and the ratio 3:1 to 10:1).
//!
//! The opening follows the excess smoothly, `a = A e / (e + Δ)`, `e` the excess rounded over a 0.2 bar knee and
//! `Δ` the excess at which it is half open, so Newton's method sees a continuous slope. A seated poppet still leaks a
//! little: 0.3 mL/min at 100 bar (manufacturers quote about five drops a minute).

use kn_units::{CubicMetersPerSecond, Pascals, SquareMeters};

use super::Fluid;
use super::orifice::orifice_flow;
use kn_net_core::stamp::{add, at, between};
use kn_net_core::{Ctx, Element, Node};

/// The opening knee's width, Pa.
const KNEE: f64 = 2e4;
/// A seated poppet's leakage conductance, m³/(s·Pa): 0.3 mL/min at 100 bar.
const SEAT_LEAKAGE: f64 = 5e-16;
/// The check's cracking pressure, Pa (0.5 bar), and the further rise at which it passes its rated flow (1 bar).
const CHECK_CRACKING: f64 = 0.5e5;
const CHECK_RISE: f64 = 1e5;
/// The excess over the setting at which the poppet is half open, Pa (20 bar).
const HALF_OPEN: f64 = 20e5;

/// `max(x, 0)` rounded over the knee: exactly zero below it, `x²/2k` across it and `x − k/2` above, with its slope.
/// A seated poppet or check passes nothing the wrong way (a smoothing with a tail let a held check pass oil from
/// 0 bar into 100 bar).
fn knee(x: f64) -> (f64, f64) {
    if x <= 0.0 {
        (0.0, 0.0)
    } else if x < KNEE {
        (x * x / (2.0 * KNEE), x / KNEE)
    } else {
        (x - KNEE / 2.0, 1.0)
    }
}

/// A counterbalance valve. Terminals: V (valve side), L (load side), X (pilot).
#[derive(Clone, Debug)]
pub struct Counterbalance {
    terminals: [Node; 3],
    setting: Pascals,
    ratio: f64,
    area: SquareMeters,
    check_slope: f64,
    fluid: Fluid,
    flow: CubicMetersPerSecond,
}

impl Counterbalance {
    /// A valve from `valve` to `load`, piloted from `pilot`, set to open at `setting` with pilot ratio `ratio`; its
    /// poppet opens to `area` and its check passes `rated` flow at 1.5 bar.
    #[must_use]
    pub fn new(
        [valve, load, pilot]: [Node; 3],
        setting: Pascals,
        ratio: f64,
        area: SquareMeters,
        rated: CubicMetersPerSecond,
        fluid: Fluid,
    ) -> Self {
        Self {
            terminals: [valve, load, pilot],
            setting,
            ratio,
            area,
            check_slope: rated.value() / CHECK_RISE,
            fluid,
            flow: CubicMetersPerSecond::ZERO,
        }
    }

    /// The poppet's opening (m²) at load pressure `pl` and pilot pressure `px`, and its derivative by the excess.
    fn opening(&self, pl: f64, px: f64) -> (f64, f64) {
        let (e, de) = knee(pl + self.ratio * px - self.setting.value());
        let a = self.area.value();
        (a * e / (e + HALF_OPEN), a * HALF_OPEN / ((e + HALF_OPEN) * (e + HALF_OPEN)) * de)
    }

    /// The flow out of the actuator through the poppet, L to V (with the seat's leak), and its derivatives by the
    /// potentials of V, L and X.
    fn metered(&self, v: &[f64]) -> (f64, [f64; 3]) {
        let (pv, pl, px) = (at(v, 0), at(v, 1), at(v, 2));
        let (a, da) = self.opening(pl, px);
        // The orifice law is linear in its area.
        let (unit, g_unit) = orifice_flow(1.0, pl - pv, self.fluid.density.value());
        let q = a * unit + SEAT_LEAKAGE * (pl - pv);
        let g = a * g_unit + SEAT_LEAKAGE;
        (q, [-g, g + da * unit, self.ratio * da * unit])
    }

    /// The flow into the actuator through the check, V to L, and its slope.
    fn checked(&self, v: &[f64]) -> (f64, f64) {
        let (open, d) = knee(at(v, 0) - at(v, 1) - CHECK_CRACKING);
        (self.check_slope * open, self.check_slope * d)
    }

    /// The flow into the actuator at the last commit (negative when it flows out).
    #[must_use]
    pub fn flow(&self) -> CubicMetersPerSecond {
        self.flow
    }
}

impl Element<f64> for Counterbalance {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (qc, gc) = self.checked(v);
        between(flows, jac, 3, (0, 1), qc, gc);
        // Out of L into V: L's row gains the flow and its slopes, V's loses them.
        let (q, g) = self.metered(v);
        add(flows, 1, q);
        add(flows, 0, -q);
        for (col, &d) in g.iter().enumerate() {
            add(jac, 3 + col, d);
            add(jac, col, -d);
        }
    }

    fn commit(&mut self, _: &Ctx, v: &[f64]) {
        self.flow = CubicMetersPerSecond::new(self.checked(v).0 - self.metered(v).0);
    }
}
