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
//! The opening the pressures call for follows the excess smoothly, `a* = A e / (e + Δ)`, `e` the excess rounded over a
//! 0.2 bar knee and `Δ` the excess at which it is half open, so Newton's method sees a continuous slope. A seated
//! poppet still leaks a little: 0.3 mL/min at 100 bar (manufacturers quote about five drops a minute).
//!
//! The poppet does not reach that opening at once: it moves against its spring, and its pilot piston draws oil through
//! a damping orifice, so the opening lags the pressures, `τ da/dt = a* − a` ([`LAG`]; a first-order lag on the
//! opening, as MathWorks' Simscape counterbalance valve models it, its "valve opening time constant" 0.06 s by default;
//! pilot-operated poppet valves are measured opening in 25 to 75 ms). It is taken by backward Euler over the step, as
//! every stored quantity in the network is: `a = (a₀ + k a*) / (1 + k)`, `k = h/τ`. Read as a static function of the
//! pressures, two valves each piloted from the other's line closed an algebraic loop whose balance folded: a boom
//! lowering under load snapped between open and shut, and Newton's method ran out its iterations across the fold
//! (decisions §25, §47). Over a step the lag scales that loop's gain by `k / (1 + k)`, 0.065 at 240 Hz.

use kn_units::{CubicMetersPerSecond, Pascals, SquareMeters};

use super::Fluid;
use super::orifice::{VALVE_TRANSITION, orifice_flow};
use kn_net_core::stamp::{add, at, between};
use kn_net_core::{Ctx, Element, Limit, Node};

/// The opening knee's width, Pa.
const KNEE: f64 = 2e4;
/// A seated poppet's leakage conductance, m³/(s·Pa): 0.3 mL/min at 100 bar.
const SEAT_LEAKAGE: f64 = 5e-16;
/// The check's cracking pressure, Pa (0.5 bar), and the further rise at which it passes its rated flow (1 bar).
const CHECK_CRACKING: f64 = 0.5e5;
const CHECK_RISE: f64 = 1e5;
/// The excess over the setting at which the poppet is half open, Pa (20 bar).
const HALF_OPEN: f64 = 20e5;
/// The poppet's opening's time constant, s: Simscape's counterbalance valve's default "valve opening time constant"
/// (MathWorks, Simscape Fluids, *Counterbalance Valve*), within the 25–75 ms measured for pilot-operated poppet valves
/// ("Dynamic Response Analysis of the Main Plunger in a Two-stage On/Off Poppet Valve for the Digital Hydraulics
/// Field", Tampere University).
const LAG: f64 = 0.06;

/// How near two knee widths counts as there: a step held to just that far was read back a rounding short of it, held
/// again, and again until Newton's method gave up, its pilot 15 bar under a vacuum (fuzz seed 2000004763, decisions §863).
const NEARLY: f64 = 0.999;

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

/// A knee's argument `x` after a Newton step from `x0`: a step from open (`x0` above an eighth of a knee width) to
/// shut (`x` at or below zero) lands at half of `x0`, or of a knee width if `x0` is beyond it; any other step is
/// kept. From within an eighth of a knee width it may shut, so a root in the shut band is still reached.
fn into_shut(x0: f64, x: f64) -> f64 {
    if x0 > KNEE / 8.0 && x <= 0.0 { kn_math::det::min(x0, KNEE) / 2.0 } else { x }
}

/// A counterbalance valve. Terminals: V (valve side), L (load side), X (pilot).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Counterbalance {
    terminals: [Node; 3],
    setting: Pascals,
    ratio: f64,
    area: SquareMeters,
    check_slope: f64,
    fluid: Fluid,
    flow: CubicMetersPerSecond,
    /// The poppet's opening at the last commit, m².
    held: f64,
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
            held: 0.0,
        }
    }

    /// The poppet's opening (m²) at the end of a step of `dt` seconds at load pressure `pl` and pilot pressure `px`,
    /// and its derivative by the excess: the opening the pressures call for, reached through the lag ([`LAG`]) from
    /// the opening at the last commit. A step that is not a positive, finite length takes the opening called for.
    fn opening(&self, dt: f64, pl: f64, px: f64) -> (f64, f64) {
        let (e, de) = knee(pl + self.ratio * px - self.setting.value());
        let a = self.area.value();
        let (wanted, slope) = (a * e / (e + HALF_OPEN), a * HALF_OPEN / ((e + HALF_OPEN) * (e + HALF_OPEN)) * de);
        let k = dt / LAG;
        if !(k.is_finite() && k > 0.0) {
            return (wanted, slope);
        }
        ((self.held + k * wanted) / (1.0 + k), k / (1.0 + k) * slope)
    }

    /// The flow out of the actuator through the poppet, L to V (with the seat's leak), and its derivatives by the
    /// potentials of V, L and X.
    ///
    /// The poppet meters one way, out of the actuator: a valve port above the load port presses it onto its seat,
    /// and oil going into the actuator takes the check. Metering both ways made the load port's balance fold: with
    /// the poppet barely pilot-open and V a little above L (the check still shut), a higher load pressure opened the
    /// poppet further and let more oil in, so the node's conductance went negative between two of its pressures and
    /// Newton's method settled in a valley with no root (issue #49).
    fn metered(&self, dt: f64, v: &[f64]) -> (f64, [f64; 3]) {
        let (pv, pl, px) = (at(v, 0), at(v, 1), at(v, 2));
        let (a, da) = self.opening(dt, pl, px);
        let (drop, d_drop) = knee(pl - pv);
        // The orifice law is linear in its area.
        let (unit, g_unit) = orifice_flow(1.0, drop, self.fluid.density.value(), VALVE_TRANSITION);
        let q = a * unit + SEAT_LEAKAGE * (pl - pv);
        let g = a * g_unit * d_drop + SEAT_LEAKAGE;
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

    fn limiting(&self) -> Limit {
        Limit::Knee
    }

    /// Each linearisation may cross the band where both paths are shut (the check below its cracking, the poppet's
    /// drop at or below zero) or the poppet's knee by at most two knee widths: inside that band the valve's slope is
    /// only its seat's leak, so a Newton step from one side jumped tens of bar to the other (issue #49). This is
    /// SPICE's junction limiting (Nagel, *SPICE2*, 1975, section 4.4) for a valve's knees; the network's line search
    /// still reads the true residual.
    ///
    /// A step from an open path back into its shut side (`into_shut`) lands inside the knee instead: at half its
    /// start, or half a knee width from it if it started further out. Within a knee width the flow grows as the
    /// square of the opening, so Newton's method from above the root does not overshoot it; from further out, where
    /// the orifice law turns concave, its tangent threw it back into the shut band, which the limit above sent out
    /// to two knee widths again: a two-point cycle that ran out its 100 iterations in stress scene A (round 8).
    fn limit(&self, prev: &[f64], v: &mut [f64]) {
        let (pv0, pl0, px0) = (at(prev, 0), at(prev, 1), at(prev, 2));
        let (pv, pl, px) = (at(v, 0), at(v, 1), at(v, 2));
        let (lo, hi) = (-CHECK_CRACKING - 2.0 * KNEE, 2.0 * KNEE);
        let (d0, mut d) = (pl0 - pv0, pl - pv);
        if d0 < NEARLY * hi && d > hi {
            d = hi;
        } else if d0 > NEARLY * lo && d < lo {
            d = lo;
        }
        // The poppet's drop (`d`) and the check's opening (`−d − cracking`) each returning to shut.
        d = into_shut(d0, d);
        d = -CHECK_CRACKING - into_shut(-d0 - CHECK_CRACKING, -d - CHECK_CRACKING);
        let set = self.setting.value();
        let pl_new = pv + d;
        let (e0, mut e) = (pl0 + self.ratio * px0 - set, pl_new + self.ratio * px - set);
        if e0 < NEARLY * 2.0 * KNEE && e > 2.0 * KNEE {
            e = 2.0 * KNEE;
        } else if e0 > NEARLY * -2.0 * KNEE && e < -2.0 * KNEE {
            e = -2.0 * KNEE;
        }
        e = into_shut(e0, e);
        if let Some(slot) = v.get_mut(1) {
            *slot = pl_new;
        }
        if self.ratio > 0.0
            && let Some(slot) = v.get_mut(2)
        {
            *slot = (e + set - pl_new) / self.ratio;
        }
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let (qc, gc) = self.checked(v);
        between(flows, jac, 3, (0, 1), qc, gc);
        // Out of L into V: L's row gains the flow and its slopes, V's loses them.
        let (q, g) = self.metered(ctx.dt.value(), v);
        add(flows, 1, q);
        add(flows, 0, -q);
        for (col, &d) in g.iter().enumerate() {
            add(jac, 3 + col, d);
            add(jac, col, -d);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let dt = ctx.dt.value();
        self.flow = CubicMetersPerSecond::new(self.checked(v).0 - self.metered(dt, v).0);
        self.held = self.opening(dt, at(v, 1), at(v, 2)).0;
    }
}
