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
//! - **Wall heat** (Woschni 1967, SAE 670931; Heywood 2018, §12.4.3 eqs. 12.19–12.20, constants as a
//!   Linköping thesis prints them, diva2:1145956, table 3.1, but for the temperature's exponent: 3.26 is Woschni's own 110 of
//!   kcal, metre, hour and technical atmosphere, which goes with −0.53, and a real engine's heats bear it out, decisions §1160):
//!   `h = 3.26 B^-0.2 p^0.8 T^-0.53 w^0.8` (W/(m²·K), `B` m, `p` kPa), `w = 2.28 S̄_p + C_2 V_d T_r (p − p_mot) / (p_r
//!   V_r)` with `C_2` = 0 before ignition and 3.24 × 10⁻³ m/(s·K) after, taken semi-implicitly over each step.
//! - **Blow-by**: orifice flow past the rings to the crankcase through `A_bb`, at the cylinder's state.
//! - **The end gas** (spark knock): the charge's temperature until the burn starts; then its own zone, compressed
//!   isentropically at its own `γ(T)` by the cylinder's pressure and cooled to the walls at the charge's Woschni rate
//!   per unit mass, `h A Δt / m` (its share of the wall in proportion to its share of the mass).

use kn_math::det;

use super::ignition::{Wiebe, diesel_delay, end_gas_delay};
use super::table::{EVO, Table};
use crate::gas;

/// The slowest crank speed an event is integrated at, rad/s (below it the cycle's time scale is held).
const SLOWEST: f64 = 5.0;
/// Woschni's velocity coefficient on mean piston speed, compression and expansion.
const C1: f64 = 2.28;
/// The velocity a slowly cranked cylinder loses its heat by, m/s. Woschni's falls away with the piston's, and by it alone a
/// cranked engine compresses its charge 80 K too hot. Fitted, not measured as a velocity: it stands for the swirl, the crevices
/// and the bare head too. With it a 2.0 l diesel at 170 rpm and −20 °C reaches 586 and 555 K at compression ratios of 17 and
/// 13.7, for the 587 and 555 K that Laget, Pacaud and Perrin give (*Oil & Gas Science and Technology* 64(3), 2009, 407–429, §4.1:
/// a model fitted to their own cranked engine's pressures). It joins Woschni's by the fourth power, so that it adds under half a
/// percent in an engine at work.
const STILL: f64 = 6.0;
/// Woschni's combustion term, m/(s·K).
const C2: f64 = 3.24e-3;

/// The share of the charge burned past which no end gas is left to follow.
const LAST: f64 = 0.999_9;

/// How long a full load's spray lasts, s (Heywood 2018, §10.5: some 20 to 25° of crank at a truck diesel's 2,000 rpm). A
/// lighter load's is shorter, but cools its charge the less anyway.
pub const SPRAY: f64 = 6.0e-3;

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
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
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
    /// The valve that lets the charge out at the top of its stroke, where an engine brake holds one open.
    pub vent: Option<Vent>,
}

/// A valve open a little into the exhaust in the closed part of a cycle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Vent {
    /// Its effective area wide open, m².
    pub area: f64,
    /// Where it begins to open and is shut again, rad from firing TDC; it lifts and falls over a quarter of that each.
    pub open: [f64; 2],
    /// The exhaust's pressure, Pa, and its temperature, K.
    pub pressure: f64,
    /// See above.
    pub temperature: f64,
}

impl Vent {
    /// How wide it stands at `theta`, m².
    fn area(&self, theta: f64) -> f64 {
        let [from, to] = self.open;
        let ramp = 0.25 * (to - from);
        self.area * ((theta - from).min(to - theta) / ramp).clamp(0.0, 1.0)
    }
}

/// How the charge burns.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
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
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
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
    /// The end gas's temperature, K: the charge's own until it starts to burn, then compressed on by the burned gas
    /// and losing heat to the walls on its own.
    pub t_end: f64,
    /// Start of combustion, rad from TDC, once ignited.
    pub ignition: Option<f64>,
    /// Peak pressure, Pa.
    pub p_max: f64,
    /// Peak temperature, K.
    pub t_max: f64,
    /// The hottest the charge that has not burned yet has been since the burn began, K: what the flame starts from.
    pub t_fresh: f64,
}

/// What goes out through `v` from `m` kg at `t` K and `p` Pa over `dt` with the crank at `theta`, kg, and its enthalpy, J: back in
/// where the exhaust stands higher.
fn vented(v: &Vent, (m, t, p): (f64, f64, f64), theta: f64, dt: f64) -> (f64, f64) {
    let rate = gas::orifice(v.area(theta), p, t, v.pressure, v.temperature, gas::gamma(t));
    // What evens the pressures out is the most a step may take: past it the flow would have turned.
    let evens = m * ((p - v.pressure) / (p * gas::gamma(t))).abs();
    if evens <= 0.0 {
        return (0.0, 0.0);
    }
    let kg = (evens * (1.0 - det::exp(-rate.abs() * dt / evens))).copysign(rate);
    let from = if rate > 0.0 { t } else { v.temperature };
    (kg, kg * (gas::energy(from) + gas::R * from))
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
            t_end: temperature,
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
        // What had burned as a step begins is what had as the last one ended: a burn that lights within a step has none before it.
        let mut burned = self.burned(burn, at(&table.theta, self.index));
        while self.index < until {
            burned = self.step(table, (burn, burned), env, omega, p, work);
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

    /// One table step, `was` of the charge burned as it begins; how much has as it ends.
    fn step(
        &mut self,
        table: &Table,
        (burn, was): (Burn, f64),
        env: &Surroundings,
        omega: f64,
        p: &mut [f64],
        work: &mut [f64],
    ) -> f64 {
        let i = self.index;
        let (th0, th1) = (at(&table.theta, i), at(&table.theta, i + 1));
        let (v0, v1) = (at(&table.volume, i), at(&table.volume, i + 1));
        let dt = (th1 - th0) / omega;
        let (m, t, p0) = (self.mass, self.temperature, at(p, i));
        self.ignite(burn, th0, th1, p0, t, dt);
        let fired = self.ignition.is_some() || matches!(burn, Burn::Spark { .. });
        let burned = self.burned(burn, th1);
        let dq = self.available * (burned - was).max(0.0);
        // Woschni, semi-implicit over the step.
        let p_mot = self.p_ivc * at(&table.motored, i);
        let c2 = if fired { C2 * env.swept * self.t_ivc / (self.p_ivc * at(&table.volume, 0)) } else { 0.0 };
        let moved = C1 * env.piston_speed;
        let moved = det::sqrt(det::sqrt(moved * moved * moved * moved + STILL * STILL * STILL * STILL));
        let w = (moved + c2 * (p0 - p_mot)).max(0.1);
        let h = env.woschni * det::exp(0.8 * det::ln(1e-3 * p0 * w) - 0.53 * det::ln(t));
        let ha = h * at(&table.area, i) * dt;
        let q_wall = ha * (t - env.wall) / (1.0 + ha / (m * gas::cv(t)));
        // Blow-by at the cylinder's state, at most a fifth of the charge a step.
        let leak = gas::orifice(env.leak, p0, t, env.crankcase, t, gas::gamma(t)) * dt;
        let dm = leak.clamp(0.0, 0.2 * m);
        let h_leak = dm * (gas::energy(t) + gas::R * t);
        // What an engine brake's valve lets out, or back in, over the step: as a tank empties through a hole, so that none of a long
        // step's flow is more than what would even the pressures out.
        let (out, h_out) = env.vent.map_or((0.0, 0.0), |v| vented(&v, (m, t, p0), 0.5 * (th0 + th1), dt));
        // The energy-exact update.
        let m1 = m - dm - out;
        let dv = v1 - v0;
        // The trapezoid's error on a polytrope `p ∝ V^-γ`, `−γ(γ+1) p ΔV³ / (12 V²)`, taken out (fourth order).
        let g = gas::gamma(t);
        let curve = -g * (g + 1.0) * p0 * dv * dv * dv / (12.0 * v0 * v1);
        let e = m * gas::energy(t) + dq - q_wall - h_leak - h_out - 0.5 * p0 * dv - curve;
        let a = 0.5 * 0.20 * m1;
        let b = m1 * (gas::cv(0.0) + 0.5 * gas::R * dv / v1);
        let t1 = 2.0 * e.max(0.0) / (b + det::sqrt((b * b + 4.0 * a * e.max(0.0)).max(0.0)));
        let p1 = m1 * gas::R * t1 / v1;
        let dw = 0.5 * (p0 + p1) * dv + curve;
        self.knock_step(burn, was, p0, dt);
        self.end_gas(burned, (p0, p1), t1, h * at(&table.area, i) * dt / m.max(1e-12), env.wall);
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
        burned
    }

    /// Advances the diesel's ignition-delay integral over a step and marks its ignition.
    fn ignite(&mut self, burn: Burn, th0: f64, th1: f64, p: f64, t: f64, dt: f64) {
        if let (Burn::Diesel { soi, aid, cooling, .. }, None) = (burn, self.ignition) {
            if th1 <= soi {
                return;
            }
            let share = if th0 < soi { (th1 - soi) / (th1 - th0) } else { 1.0 };
            let before = self.delay;
            // What of the spray has gone in by now, and so cools what it is to light: all of it in a slow, cold crank's long
            // delay, and little of it in a running engine's short one.
            let since = 0.5 * (th0.max(soi) + th1) - soi;
            let sprayed = since / (th1 - th0) * dt / SPRAY;
            self.delay += share * dt / diesel_delay(p, t - cooling * sprayed.min(1.0) + aid);
            if self.delay >= 1.0 {
                // Where in the step the integral reached one.
                let f = (1.0 - before) / (self.delay - before).max(1e-12);
                self.ignition = Some(th0.max(soi) + f * (th1 - th0.max(soi)));
            }
        }
    }

    /// Advances the end gas's knock integral over a step that began with `burned` of the charge burned, while that is not nearly all.
    fn knock_step(&mut self, burn: Burn, burned: f64, p: f64, dt: f64) {
        if let Burn::Spark { ron, .. } = burn
            && burned < 0.95
            && p > self.p_ivc
        {
            self.knock += dt / end_gas_delay(p, self.t_end, ron);
        }
    }

    /// Carries the end gas to the step's end, with `burned` of the charge burned by then, while there is any: the charge's temperature `t1` while nothing has burned; once
    /// burning, compressed isentropically from `p0` to `p1` at its own `γ` and cooled to the walls (at `wall`) at the
    /// charge's Woschni rate per unit mass, `hAΔt/m` (`loss`), semi-implicitly.
    fn end_gas(&mut self, burned: f64, (p0, p1): (f64, f64), t1: f64, loss: f64, wall: f64) {
        if burned <= 0.0 || p0 <= 0.0 {
            self.t_end = t1;
            return;
        }
        if burned > LAST {
            return;
        }
        let t = self.t_end;
        let g = gas::gamma(t);
        let squeezed = t * det::pow(p1 / p0, (g - 1.0) / g);
        let k = loss / (gas::cv(t) + gas::R);
        self.t_end = (squeezed + k * wall) / (1.0 + k);
        self.t_fresh = self.t_fresh.max(self.t_end);
    }

    /// The gas's sensible energy now, J.
    #[must_use]
    pub fn energy(&self) -> f64 {
        self.mass * gas::energy(self.temperature)
    }
}
