//! Coolant that a failed head gasket lets into a cylinder (`machines-engines.md` §5, §7.2).
//!
//! While the engine burns it in the open half of the cycle, when nothing in the cylinder holds the water's pressure off, it
//! goes out of the exhaust as steam. Once the engine stands the water runs in and gathers on the piston, and past the rings
//! into the sump. At the next start the piston comes up to it:
//!
//! ```text
//! drawn      ṁ = C_d A √(2 ρ (p_water − p_open)),    for the half of the cycle that is open, or all the time at rest
//! locked     V(θ) ≤ V_pool with the valves shut: the crank stands
//! bent       δ = (½ J ω² − F²/2k) / F,    what the rod folds by when it was turning, F the load it buckles at
//! ```
//!
//! Whether it locks goes by where it stood. A cylinder that comes to the end of its exhaust stroke first pushes the water out of
//! its open valve, all but what its clearance holds, and passes the next time. One turned over slowly only stands; one that the
//! others have already fired up bends its rod, and its piston never comes to the top again.

use core::f64::consts::PI;

use kn_math::det;

use super::condition::Condition;
use super::io::Inputs;
use super::step::Engine;
use crate::spec::Geometry;

/// A 50 % glycol coolant's density at 80 °C, kg/m³, and the heat that boils it off, J/kg.
const WATER: (f64, f64) = (1_030.0, 2.0e6);
/// Where water boils in the exhaust, K.
const BOILS: f64 = 373.15;
/// A sharp hole's discharge.
const HOLE: f64 = 0.62;
/// The least crank speed at which water in a cylinder is blown out with its exhaust as fast as it comes, rad/s (200 rpm).
const BLOWS: f64 = 200.0 * PI / 30.0;
/// The gas pressure a rod's buckling load is built for, Pa: three times a hard-worked diesel's 180 bar (estimate).
const BUILT: f64 = 540e5;
/// What a rod shortens by, elastically, as it comes to that load, over its length (estimate: 0.3 % is a forged steel's yield).
const SPRINGS: f64 = 3e-3;
/// The least compression ratio at which a diesel still lights its fuel warm (estimate).
const LIGHTS: f64 = 12.0;

/// What water did in the cylinders over a step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Wet {
    /// Coolant drawn in, and coolant past the rings into the sump, kg/s.
    pub coolant: [f64; 2],
    /// Steam blown out, kg.
    pub steam: f64,
    /// The torque a piston on water holds the crank by, N·m; none while they are all free.
    pub locked: Option<f64>,
}

impl Condition {
    /// Whether what a bent rod leaves of its cylinder's compression still lights a diesel's fuel.
    pub(super) fn lights(&self, g: &Geometry) -> bool {
        let clearance = g.clearance() + g.piston_area() * self.rod.max(0.0);
        1.0 + g.swept() / clearance > LIGHTS
    }
}

/// The load a rod buckles at, N.
fn buckles(g: &Geometry) -> f64 {
    BUILT * g.piston_area()
}

impl Engine {
    /// The water in every cylinder over the step.
    pub(super) fn step_water(&mut self, i: &Inputs) -> Wet {
        let mut cylinders = core::mem::take(&mut self.cylinders);
        let mut wet = Wet::default();
        for c in &mut cylinders {
            let tdc = c.start - self.table.ivc();
            if c.condition.gasket > 0.0 || c.condition.pool > 0.0 {
                self.wet(&mut c.condition, tdc, i, &mut wet);
            }
        }
        self.cylinders = cylinders;
        wet
    }

    /// The water in a cylinder in state `c`, whose firing top dead centre is at `tdc`.
    fn wet(&self, c: &mut Condition, tdc: f64, i: &Inputs, out: &mut Wet) {
        let (g, dt, (rho, _)) = (&self.spec.geometry, i.dt, WATER);
        let turning = i.omega > BLOWS;
        let open = if turning { 0.5 * (self.air.p_intake + self.air.p_exhaust) } else { i.p_ambient };
        let share = if turning { 0.5 } else { 1.0 };
        let head = (i.p_ambient + i.water - open).max(0.0);
        let holds = |theta: f64| rho * g.volume(theta - tdc);
        // No more goes in than there is room for over the piston.
        let runs = share * HOLE * c.gasket.max(0.0) * det::sqrt(2.0 * rho * head) * dt;
        let drawn = if i.water > 0.0 { runs.min((holds(i.theta) - c.pool).max(0.0)) } else { 0.0 };
        out.coolant[0] += drawn / dt;
        c.pool += drawn;
        let past = HOLE * self.spec.leak * g.bore * c.rings.max(0.0);
        let deep = c.pool / (rho * g.piston_area());
        let seeps = (past * rho * det::sqrt(2.0 * 9.81 * deep) * dt).min(c.pool);
        c.pool -= seeps;
        out.coolant[1] += seeps / dt;

        // Its place in the cycle, from its firing top dead centre.
        let period = self.table.period;
        let at = (i.theta - tdc + 0.5 * period).rem_euclid(period) - 0.5 * period;
        let shut = (self.table.ivc()..0.0).contains(&at);
        let next = at + i.omega.max(0.0) * dt;
        if shut && i.omega >= 0.0 && c.pool > rho * g.clearance() {
            if rho * g.volume(next.min(0.0)) <= c.pool {
                let load = buckles(g);
                let energy = 0.5 * self.spec.inertia * i.omega * i.omega - 0.5 * load * SPRINGS * g.rod;
                c.rod += (energy / load).max(0.0);
                out.locked = Some(load * g.crank());
            }
        } else if !shut && at < 0.0 && i.omega > 0.0 {
            // The exhaust stroke's end lies behind it: what stood over the clearance went out of the valve.
            c.pool = c.pool.min(rho * g.clearance());
        }
        if turning && !shut {
            out.steam += c.pool;
            c.pool = 0.0;
        }
    }

    /// What boiling `steam` kg/s takes out of an exhaust of `flow` kg/s that holds `heat` J/(kg·K) and stands at `t` K, K: no
    /// more than brings it to the boiling point, past which the rest goes out as water.
    pub(super) fn quenched(steam: f64, (flow, heat, t): (f64, f64, f64)) -> f64 {
        if flow > 1e-6 { (steam * WATER.1 / (flow * heat)).min((t - BOILS).max(0.0)) } else { 0.0 }
    }
}
