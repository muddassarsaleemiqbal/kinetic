//! The mean-value air path (`machines-engines.md` §2.2–§2.3; Hendricks & Sorenson 1990; Guzzella & Onder 2010, §2.3
//! and §2.6): filling and emptying of a fixed topology compiled from the placed parts.
//!
//! ```text
//! filter:      p₁ = p_amb − k_f |ṁ_c|^1.75                                   (ISO 5011's clean-element law)
//! compressor:  p₂ = p₁ Π_c(ṁ_c, ω_tc) on the forward or the reversed branch    (Greitzer 1976, large B)
//! boost:       dp₂/dt = R T_ic / V₂ · (ṁ_c(p₂) − ṁ_out)
//! cooler:      T_ic = T₂ − ε (T₂ − T_sink)
//! manifold:    dp_m/dt = R T_m / V_m · (ṁ_thr + ṁ_egr − ṁ_cyl),   ṁ_cyl = k_cyl ω p_m / T_m
//! exhaust:     dp₃/dt = R T₃ / V₃ · (ṁ_exh − ṁ_t − ṁ_wg − ṁ_egr)
//! EGR:         dx/dt = (ṁ_egr − x (ṁ_thr + ṁ_egr)) / m_m
//! rotor:       J ω dω/dt = P_t − P_c − loss
//! ```
//!
//! Without a throttle (a diesel) the boost plenum and the manifold are one volume, `p_m = p₂ − Δp_ic`. Each pressure
//! is stepped linearly implicitly (`Δp = Δt f / (1 − Δt ∂f/∂p)`), stable at 240 Hz for every size.
//!
//! **Surge** is Greitzer's large-`B` limit: the duct's inertia is far faster than the plenum (its Helmholtz mode is
//! 50–100 Hz on a car's plenum, and its growth rate left of the peak several thousand per second, which no 240 Hz
//! step resolves), so the flow sits on a stable branch of the speed line and jumps. Forward, past the peak's pressure,
//! it jumps to reversed flow; reversed, below the shut-off pressure, back forward. The plenum's emptying and filling
//! between the jumps sets the deep-surge cycle (5–15 Hz), which 240 Hz resolves.

use super::{Compressor, Rotor, Turbine};
use crate::gas::{self, GAMMA_AIR, GAMMA_EXHAUST, R};

/// The pressure step of the numerical slopes, Pa.
const PROBE: f64 = 10.0;

/// A turbocharger.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Turbo {
    /// The compressor.
    pub compressor: Compressor,
    /// The turbine.
    pub turbine: Turbine,
    /// The rotor.
    pub rotor: Rotor,
}

/// The compiled air path's parameters.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirPath {
    /// Air filter, `Δp = k ṁ^1.75`, Pa/(kg/s)^1.75.
    pub filter: f64,
    /// The turbocharger, if any.
    pub turbo: Option<Turbo>,
    /// Charge cooler effectiveness (0 for none).
    pub intercooler: f64,
    /// Charge cooler pressure loss, `Δp = k ṁ²`, Pa/(kg/s)².
    pub intercooler_loss: f64,
    /// Throttle's effective area wide open, m² (0 for none).
    pub throttle: f64,
    /// Throttle's area closed (the idle air), m².
    pub idle: f64,
    /// EGR valve's effective area open, m² (0 for none).
    pub egr: f64,
    /// EGR cooler effectiveness.
    pub egr_cooler: f64,
    /// Boost plenum (compressor to throttle, or to the ports without one), m³.
    pub boost_volume: f64,
    /// Intake manifold after the throttle, m³.
    pub intake_volume: f64,
    /// Exhaust manifold, m³.
    pub exhaust_volume: f64,
    /// Exhaust system's effective area to the tailpipe when there is no turbine, m².
    pub tailpipe: f64,
}

/// What the air path reads each step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AirInputs {
    /// Ambient pressure at the intake mouth, Pa.
    pub p_ambient: f64,
    /// Ambient temperature, K.
    pub t_ambient: f64,
    /// Crank speed, rad/s.
    pub omega: f64,
    /// `k_cyl = η_v V_disp / (2π n_R R)`: the cylinders' breathing, so `ṁ_cyl = k ω p_m / T_m`.
    pub breathing: f64,
    /// Gas leaving the cylinders, kg/s.
    pub exhaust_flow: f64,
    /// Its temperature, K.
    pub t_exhaust: f64,
    /// Pressure after the turbine (aftertreatment and silencer back pressure on the ambient), Pa.
    pub p_after: f64,
    /// Throttle, 0 closed to 1 open.
    pub throttle: f64,
    /// VGT vanes, 0 closed to 1 open.
    pub vanes: f64,
    /// Wastegate, 0 shut to 1 open.
    pub wastegate: f64,
    /// EGR valve, 0 shut to 1 open.
    pub egr: f64,
    /// The coolant the EGR cooler rejects into, K.
    pub t_coolant: f64,
    /// The air filter's drag over a clean one's.
    pub filter: f64,
    /// The charge cooler's sink (ambient air, or its own coolant), K.
    pub t_sink: f64,
    /// The rotor's bearing-loss multiplier.
    pub bearing: f64,
}

/// The air path's state and its last step's flows.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirState {
    /// Compressor duct flow, kg/s.
    pub flow: f64,
    /// The flow through the air filter: the compressor's, evened out by the duct between them, kg/s.
    pub drawn: f64,
    /// Boost plenum pressure, Pa.
    pub p_boost: f64,
    /// Intake manifold pressure, Pa.
    pub p_intake: f64,
    /// Exhaust manifold pressure, Pa.
    pub p_exhaust: f64,
    /// Turbo shaft speed, rad/s.
    pub omega_tc: f64,
    /// EGR mass fraction in the manifold.
    pub x_egr: f64,
    /// Intake manifold temperature, K.
    pub t_intake: f64,
    /// Charge temperature after the cooler, K.
    pub t_charge: f64,
    /// Fresh air into the manifold, kg/s.
    pub flow_in: f64,
    /// EGR into the manifold, kg/s.
    pub flow_egr: f64,
    /// Cylinder flow, kg/s.
    pub flow_cylinders: f64,
    /// Exhaust through turbine, wastegate or tailpipe, kg/s.
    pub flow_out: f64,
    /// Compressor power, W.
    pub power_compressor: f64,
    /// Turbine power, W.
    pub power_turbine: f64,
    /// Rotor bearing loss, W.
    pub power_bearing: f64,
    /// Compressor flow coefficient.
    pub phi: f64,
    /// Heat out of the charge cooler, W.
    pub q_intercooler: f64,
    /// Heat out of the EGR cooler, W.
    pub q_egr: f64,
    /// Compressor outlet temperature, K.
    pub t_compressor: f64,
    /// True while the compressor is on its reversed branch, in surge.
    pub surging: bool,
}

impl AirState {
    /// At rest at ambient.
    #[must_use]
    pub fn ambient(p: f64, t: f64) -> Self {
        Self {
            flow: 0.0,
            drawn: 0.0,
            p_boost: p,
            p_intake: p,
            p_exhaust: p,
            omega_tc: 0.0,
            x_egr: 0.0,
            t_intake: t,
            t_charge: t,
            flow_in: 0.0,
            flow_egr: 0.0,
            flow_cylinders: 0.0,
            flow_out: 0.0,
            power_compressor: 0.0,
            power_turbine: 0.0,
            power_bearing: 0.0,
            phi: 0.0,
            q_intercooler: 0.0,
            q_egr: 0.0,
            t_compressor: t,
            surging: false,
        }
    }
}

/// How long the duct between the air filter and the engine evens the flow through the filter out over, s (an estimate: a
/// few litres of air at a kilopascal or two of the filter's drag).
const DUCT: f64 = 0.02;

/// One linearly implicit step of `dp/dt = f(p)`.
fn implicit(p: f64, dt: f64, f: impl Fn(f64) -> f64) -> f64 {
    let f0 = f(p);
    let slope = (f(p + PROBE) - f0) / PROBE;
    p + dt * f0 / (1.0 - dt * slope.min(0.0))
}

impl AirPath {
    /// Cylinder flow at manifold `p_m`, `t_m`.
    fn cylinders(i: &AirInputs, p_m: f64, t_m: f64) -> f64 {
        i.breathing * i.omega.max(0.0) * p_m / t_m
    }

    /// Steps the path over `dt`.
    pub fn step(&self, s: &mut AirState, i: &AirInputs, dt: f64) {
        let k_f = self.filter * i.filter.max(0.0);
        // Against the flow, which in surge comes back out through it.
        s.drawn += (s.flow - s.drawn) * dt / (DUCT + dt);
        let p1 = i.p_ambient - s.drawn.signum() * k_f * kn_math::det::pow(s.drawn.abs().max(1e-6), 1.75);
        let t1 = i.t_ambient;
        let egr_out = |p3: f64, pm: f64, t3: f64, tm: f64| {
            gas::orifice(self.egr * i.egr.clamp(0.0, 1.0), p3, t3, pm, tm, GAMMA_EXHAUST).max(0.0)
        };
        let throttle_area = self.idle + (self.throttle - self.idle).max(0.0) * i.throttle.clamp(0.0, 1.0);
        let t_m = s.t_intake;
        let flow_egr = egr_out(s.p_exhaust, s.p_intake, i.t_exhaust, t_m);
        match self.turbo {
            Some(turbo) => self.step_boost(s, i, &turbo, p1, t1, throttle_area, flow_egr, dt),
            None => {
                s.p_boost = p1;
                s.t_charge = t1;
                s.t_compressor = t1;
                s.power_compressor = 0.0;
                s.phi = 0.0;
                if self.throttle <= 0.0 {
                    s.p_intake = p1;
                }
            }
        }
        if self.throttle > 0.0 {
            let (p2, tc, vm) = (s.p_boost, s.t_charge, self.intake_volume);
            s.p_intake = implicit(s.p_intake, dt, |pm| {
                let thr = gas::orifice(throttle_area, p2, tc, pm, t_m, GAMMA_AIR);
                R * t_m / vm * (thr + flow_egr - Self::cylinders(i, pm, t_m))
            });
            s.flow_in = gas::orifice(throttle_area, p2, tc, s.p_intake, t_m, GAMMA_AIR);
        } else if self.turbo.is_some() {
            s.p_intake = s.p_boost - self.intercooler_loss * s.flow * s.flow.abs();
            s.flow_in = s.flow;
        }
        s.flow_cylinders = Self::cylinders(i, s.p_intake, t_m);
        if self.turbo.is_none() {
            s.flow = (s.flow_cylinders - flow_egr).max(0.0);
            s.flow_in = s.flow;
        }
        self.step_exhaust(s, i, egr_out, dt);
        // EGR: its cooler, its share of the manifold, and the manifold's mixed temperature.
        let flow_egr = egr_out(s.p_exhaust, s.p_intake, i.t_exhaust, t_m);
        let t_egr = i.t_exhaust - self.egr_cooler * (i.t_exhaust - i.t_coolant);
        s.q_egr = flow_egr * gas::CP_EXHAUST * (i.t_exhaust - t_egr);
        s.flow_egr = flow_egr;
        let m_m = s.p_intake * (self.intake_volume + self.boost_volume) / (R * t_m);
        let through = (s.flow_in + flow_egr).max(0.0);
        s.x_egr = ((s.x_egr * m_m + dt * flow_egr) / (m_m + dt * through)).clamp(0.0, 1.0);
        s.t_intake =
            if through > 1e-6 { (s.flow_in.max(0.0) * s.t_charge + flow_egr * t_egr) / through } else { s.t_charge };
    }

    /// The boost plenum on the compressor's branch, then the charge cooler.
    #[expect(clippy::too_many_arguments, reason = "the boost step's whole input")]
    fn step_boost(
        &self,
        s: &mut AirState,
        i: &AirInputs,
        turbo: &Turbo,
        p1: f64,
        t1: f64,
        area: f64,
        egr: f64,
        dt: f64,
    ) {
        let c = turbo.compressor;
        let w = s.omega_tc;
        let (peak, shutoff) = c.limits(w, t1);
        if s.surging && s.p_boost < p1 * shutoff {
            s.surging = false;
        } else if !s.surging && s.p_boost > p1 * peak {
            s.surging = true;
        }
        let reversed = s.surging;
        // The branch's flow at a plenum pressure, held at the branch's end past it.
        let flow = |p2: f64| {
            let limit = if reversed { shutoff } else { peak };
            c.flow_at(
                (p2 / p1).max(if reversed { limit } else { 0.0 }).min(if reversed { f64::MAX } else { limit }),
                reversed,
                w,
                p1,
                t1,
            )
            .unwrap_or(0.0)
        };
        let t_charge = s.t_charge;
        let (t_m, v2, pm0) = (s.t_intake, self.boost_volume, s.p_intake);
        let out = |p2: f64, f: f64| {
            if self.throttle > 0.0 {
                gas::orifice(area, p2, t_charge, pm0, t_m, GAMMA_AIR)
            } else {
                let pm = p2 - self.intercooler_loss * f * f.abs();
                Self::cylinders(i, pm, t_m) - egr
            }
        };
        s.p_boost = implicit(s.p_boost, dt, |p2| {
            let f = flow(p2);
            R * t_charge / v2 * (f - out(p2, f))
        })
        .max(0.2 * p1);
        s.flow = flow(s.p_boost);
        let point = c.point(s.flow, w, p1, t1);
        s.t_charge = point.outlet - self.intercooler * (point.outlet - i.t_sink);
        s.t_compressor = point.outlet;
        s.power_compressor = point.power;
        s.phi = point.phi;
        s.q_intercooler = s.flow.max(0.0) * gas::CP_AIR * (point.outlet - s.t_charge);
    }

    /// The exhaust manifold, then the rotor.
    fn step_exhaust(&self, s: &mut AirState, i: &AirInputs, egr: impl Fn(f64, f64, f64, f64) -> f64, dt: f64) {
        let (t3, pm, tm, v3, p4) = (i.t_exhaust, s.p_intake, s.t_intake, self.exhaust_volume, i.p_after);
        let out = |p3: f64| match self.turbo {
            Some(t) => {
                let pt = t.turbine.point(p3, t3, p4, s.omega_tc, i.vanes, i.wastegate);
                pt.wheel + pt.bypass
            }
            None => gas::orifice(self.tailpipe, p3, t3, p4, t3, GAMMA_EXHAUST).max(0.0),
        };
        s.p_exhaust = implicit(s.p_exhaust, dt, |p3| R * t3 / v3 * (i.exhaust_flow - out(p3) - egr(p3, pm, t3, tm)));
        s.p_exhaust = s.p_exhaust.max(0.5 * p4);
        s.flow_out = out(s.p_exhaust);
        if let Some(t) = self.turbo {
            let pt = t.turbine.point(s.p_exhaust, t3, p4, s.omega_tc, i.vanes, i.wastegate);
            s.power_turbine = pt.power;
            let before = s.omega_tc;
            s.omega_tc = t.rotor.step(before, dt, pt.power, s.power_compressor, i.bearing);
            s.power_bearing = t.rotor.loss * i.bearing * s.omega_tc * s.omega_tc;
        }
    }
}
