//! One cylinder's closed cycle, from IVC to EVO, integrated over the angle table in two stages: compression to the
//! fuel decision (the start of injection, or the spark), then combustion and expansion with the fuel decided there.
//!
//! Each step from point `i` to `i + 1` is exact in energy for the trapezoidal work `½ (p_i + p_{i+1}) ΔV`:
//!
//! ```text
//! m' u(T') + ½ m' R T' ΔV / V' = m u(T) + ΔQ_comb − ΔQ_wall − Δm_bb h(T) − ½ p ΔV
//! ```
//!
//! less the trapezoid's own error on a polytrope (so 28 compression points read the compression temperature within
//! 1 K of the exact isentrope), a quadratic in `T'` since `u` is (`gas`). The cycle's books close to round-off: what
//! goes in as released heat
//! comes out as work, wall heat, blow-by enthalpy and the gas's energy at EVO.
//!
//! - **Wall heat** (Woschni 1967, SAE 670931; Heywood 2018, §12.4.3 eqs. 12.19–12.20, constants **from memory**):
//!   `h = 3.26 B^-0.2 p^0.8 T^-0.55 w^0.8` (W/(m²·K), `B` m, `p` kPa), `w = 2.28 S̄_p + C_2 V_d T_r (p − p_mot) / (p_r
//!   V_r)` with `C_2` = 0 before ignition and 3.24 × 10⁻³ m/(s·K) after, taken semi-implicitly over each step.
//! - **Blow-by**: orifice flow past the rings to the crankcase through `A_bb`, at the cylinder's state.

use kn_math::det;

use super::ignition::{Wiebe, diesel_delay, end_gas_delay};
use super::table::{EVO, Table};
use crate::gas;

/// The slowest crank speed an event is integrated at, rad/s (below it the cycle's time scale is held).
const SLOWEST: f64 = 5.0;
/// Woschni's velocity coefficient on mean piston speed, compression and expansion.
const C1: f64 = 2.28;
/// Woschni's combustion term, m/(s·K).
const C2: f64 = 3.24e-3;
/// The end gas's `γ` for its isentropic compression.
const GAMMA_END_GAS: f64 = 1.35;

/// Reads `v[i]`, or 0 past the end.
fn at(v: &[f64], i: usize) -> f64 {
    v.get(i).copied().unwrap_or(0.0)
}

/// Writes `v[i]` if it exists.
fn put(v: &mut [f64], i: usize, x: f64) {
    if let Some(slot) = v.get_mut(i) {
        *slot = x;
    }
}

/// What the cylinder works in: its speed, walls, crankcase and rings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Surroundings {
    /// Crank speed, rad/s.
    pub omega: f64,
    /// Mean piston speed, m/s.
    pub piston_speed: f64,
    /// Wall temperature, K.
    pub wall: f64,
    /// Crankcase pressure, Pa.
    pub crankcase: f64,
    /// Effective blow-by area, m².
    pub leak: f64,
    /// Woschni's size factor `3.26 B^-0.2` times any knock multiplier.
    pub woschni: f64,
    /// Swept volume, m³.
    pub swept: f64,
}

/// How the charge burns.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Burn {
    /// No fuel, or no spark: the cycle is motored.
    None,
    /// A spark at `spark` (rad from TDC) through a burn of `duration`, with end gas of octane `ron`.
    Spark {
        /// Spark angle.
        spark: f64,
        /// Burn duration.
        duration: f64,
        /// Research octane.
        ron: f64,
    },
    /// Injection from `soi`; burns over `duration` from its ignition; `aid` (K) a glow plug's assist, `cooling` (K) the
    /// spray's evaporative cooling of the charge it ignites in.
    Diesel {
        /// Start of injection.
        soi: f64,
        /// Burn duration.
        duration: f64,
        /// Starting aid.
        aid: f64,
        /// Evaporative cooling.
        cooling: f64,
    },
}

/// A cycle in progress, and its books at EVO.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Closed {
    /// The point reached.
    pub index: usize,
    /// Trapped mass now, kg.
    pub mass: f64,
    /// Gas temperature now, K.
    pub temperature: f64,
    /// Pressure at IVC, Pa.
    pub p_ivc: f64,
    /// Temperature at IVC, K.
    pub t_ivc: f64,
    /// Mass at IVC, kg.
    pub m_ivc: f64,
    /// Heat available from the fuel, J.
    pub available: f64,
    /// Heat released, J.
    pub released: f64,
    /// Wall heat, J.
    pub wall: f64,
    /// Blow-by enthalpy, J.
    pub blowby: f64,
    /// Blow-by mass, kg.
    pub blowby_mass: f64,
    /// Closed-cycle work, J.
    pub work: f64,
    /// Ignition delay integral (diesel) so far.
    pub delay: f64,
    /// Knock integral (spark) so far.
    pub knock: f64,
    /// Start of combustion, rad from TDC, once ignited.
    pub ignition: Option<f64>,
    /// Peak pressure, Pa.
    pub p_max: f64,
    /// Peak temperature, K.
    pub t_max: f64,
}

impl Closed {
    /// A cycle trapped at IVC with mass `mass` at `temperature`; writes the first point of `p` and `work`.
    #[must_use]
    pub fn trap(table: &Table, mass: f64, temperature: f64, p: &mut [f64], work: &mut [f64]) -> Self {
        let v0 = at(&table.volume, 0);
        let p0 = mass * gas::R * temperature / v0;
        put(p, 0, p0);
        put(work, 0, 0.0);
        Self {
            mass,
            temperature,
            p_ivc: p0,
            t_ivc: temperature,
            m_ivc: mass,
            p_max: p0,
            t_max: temperature,
            ..Self::default()
        }
    }

    /// Integrates on to point `until` (at most EVO), burning `burn` with `available` joules of fuel heat.
    #[expect(clippy::too_many_arguments, reason = "one cycle step's whole input, read once")]
    pub fn advance(
        &mut self,
        table: &Table,
        until: usize,
        burn: Burn,
        available: f64,
        env: &Surroundings,
        p: &mut [f64],
        work: &mut [f64],
    ) {
        self.available = available;
        let omega = env.omega.abs().max(SLOWEST);
        let until = until.min(EVO);
        while self.index < until {
            self.step(table, burn, env, omega, p, work);
        }
    }

    /// The burned fraction at `theta` under `burn`, given the ignition found so far.
    fn burned(&self, burn: Burn, theta: f64) -> f64 {
        match (burn, self.ignition) {
            (Burn::Spark { spark, duration, .. }, _) => Wiebe { start: spark, duration, shape: 2 }.burned(theta),
            (Burn::Diesel { duration, .. }, Some(start)) => Wiebe { start, duration, shape: 1 }.burned(theta),
            _ => 0.0,
        }
    }

    /// One table step.
    fn step(&mut self, table: &Table, burn: Burn, env: &Surroundings, omega: f64, p: &mut [f64], work: &mut [f64]) {
        let i = self.index;
        let (th0, th1) = (at(&table.theta, i), at(&table.theta, i + 1));
        let (v0, v1) = (at(&table.volume, i), at(&table.volume, i + 1));
        let dt = (th1 - th0) / omega;
        let (m, t, p0) = (self.mass, self.temperature, at(p, i));
        self.ignite(burn, th0, th1, p0, t, dt);
        let fired = self.ignition.is_some() || matches!(burn, Burn::Spark { .. });
        let dq = self.available * (self.burned(burn, th1) - self.burned(burn, th0)).max(0.0);
        // Woschni, semi-implicit over the step.
        let p_mot = self.p_ivc * at(&table.motored, i);
        let c2 = if fired { C2 * env.swept * self.t_ivc / (self.p_ivc * at(&table.volume, 0)) } else { 0.0 };
        let w = (C1 * env.piston_speed + c2 * (p0 - p_mot)).max(0.1);
        let h = env.woschni * det::exp(0.8 * det::ln(1e-3 * p0 * w) - 0.55 * det::ln(t));
        let ha = h * at(&table.area, i) * dt;
        let q_wall = ha * (t - env.wall) / (1.0 + ha / (m * gas::cv(t)));
        // Blow-by at the cylinder's state, at most a fifth of the charge a step.
        let leak = gas::orifice(env.leak, p0, t, env.crankcase, t, gas::gamma(t)) * dt;
        let dm = leak.clamp(0.0, 0.2 * m);
        let h_leak = dm * (gas::energy(t) + gas::R * t);
        // The energy-exact update.
        let m1 = m - dm;
        let dv = v1 - v0;
        // The trapezoid's error on a polytrope `p ∝ V^-γ`, `−γ(γ+1) p ΔV³ / (12 V²)`, taken out (fourth order).
        let g = gas::gamma(t);
        let curve = -g * (g + 1.0) * p0 * dv * dv * dv / (12.0 * v0 * v1);
        let e = m * gas::energy(t) + dq - q_wall - h_leak - 0.5 * p0 * dv - curve;
        let a = 0.5 * 0.20 * m1;
        let b = m1 * (gas::cv(0.0) + 0.5 * gas::R * dv / v1);
        let t1 = 2.0 * e.max(0.0) / (b + det::sqrt((b * b + 4.0 * a * e.max(0.0)).max(0.0)));
        let p1 = m1 * gas::R * t1 / v1;
        let dw = 0.5 * (p0 + p1) * dv + curve;
        self.knock_step(burn, th0, p0, dt);
        self.mass = m1;
        self.temperature = t1;
        self.released += dq;
        self.wall += q_wall;
        self.blowby += h_leak;
        self.blowby_mass += dm;
        self.work += dw;
        self.p_max = self.p_max.max(p1);
        self.t_max = self.t_max.max(t1);
        put(p, i + 1, p1);
        put(work, i + 1, at(work, i) + dw);
        self.index = i + 1;
    }

    /// Advances the diesel's ignition-delay integral over a step and marks its ignition.
    fn ignite(&mut self, burn: Burn, th0: f64, th1: f64, p: f64, t: f64, dt: f64) {
        if let (Burn::Diesel { soi, aid, cooling, .. }, None) = (burn, self.ignition) {
            if th1 <= soi {
                return;
            }
            let share = if th0 < soi { (th1 - soi) / (th1 - th0) } else { 1.0 };
            let before = self.delay;
            self.delay += share * dt / diesel_delay(p, t - cooling + aid);
            if self.delay >= 1.0 {
                // Where in the step the integral reached one.
                let f = (1.0 - before) / (self.delay - before).max(1e-12);
                self.ignition = Some(th0.max(soi) + f * (th1 - th0.max(soi)));
            }
        }
    }

    /// Advances the end gas's knock integral while it is mostly unburned.
    fn knock_step(&mut self, burn: Burn, th0: f64, p: f64, dt: f64) {
        if let Burn::Spark { ron, .. } = burn
            && self.burned(burn, th0) < 0.95
            && p > self.p_ivc
        {
            let t_u = self.t_ivc * det::pow(p / self.p_ivc, (GAMMA_END_GAS - 1.0) / GAMMA_END_GAS);
            self.knock += dt / end_gas_delay(p, t_u, ron);
        }
    }

    /// The gas's sensible energy now, J.
    #[must_use]
    pub fn energy(&self) -> f64 {
        self.mass * gas::energy(self.temperature)
    }
}
