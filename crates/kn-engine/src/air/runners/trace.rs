//! One intake stroke through one runner.

use core::f64::consts::PI;

use kn_math::det;

use super::{Tuning, Valves};
use crate::gas::{GAMMA_AIR, R};
use crate::spec::Geometry;

/// The manifold's pressure, Pa, and temperature, K, that the stroke is worked out at: a filling is a ratio, and what little it
/// moves with them is left out.
const PLENUM: (f64, f64) = (1e5, 310.0);
/// The exhaust manifold's, on a pipe that is free to flow.
const EXHAUST: (f64, f64) = (1.05e5, 1000.0);
/// What a valve passes of its curtain (Heywood 2018, §6.3.2: 0.6 to 0.7 of it over most of its lift).
const CURTAIN: f64 = 0.65;
/// The runner's friction factor and its mouth's loss with a bell on it, and the port's bends (estimates).
const PIPE: (f64, f64) = (0.03, 0.4);
/// The crank angle of a step, rad.
const STEP: f64 = 0.5 * PI / 180.0;
/// The Mach number the flow through the valve's least area chokes at in the mean (Heywood 2018, §6.3.3).
const CHOKED: f64 = 0.58;
/// The knee under which an orifice runs linear, Pa.
const KNEE: f64 = 100.0;
/// A cylinder's air and gas take up heat as they come in: how much hotter the walls make it is `EngineSpec::breathing`'s.
const GAMMA: f64 = GAMMA_AIR;

/// The least flow area of `n` valves `across` m at `share` of the angle they are open for, lifted `lift`: a sine squared's lift, and
/// no more than their seats.
fn area((n, across, lift): (f64, f64, f64), share: f64) -> f64 {
    if !(0.0..=1.0).contains(&share) {
        return 0.0;
    }
    let s = det::sin(PI * share);
    n * PI * across * (CURTAIN * lift * s * s).min(0.25 * 0.8 * across)
}

/// The fresh charge a cylinder has shut in, over its swept volume at the plenum's density, turning at `omega` rad/s with a runner
/// `length` m long and its inlet cam brought `cam` rad forward.
#[must_use]
pub fn filling(g: &Geometry, tuning: &Tuning, (length, cam): (f64, f64), omega: f64) -> f64 {
    let Valves { inlet, open, exhaust, shut } = tuning.valves;
    let omega = omega.max(1.0);
    let (p0, t0) = PLENUM;
    let rho = p0 / (R * t0);
    let bore = tuning.runner.bore;
    let pipe = 0.25 * PI * bore * bore;
    let (friction, mouth) = PIPE;
    let along = (mouth + friction * length / bore) / (pipe * pipe);
    // The piston's top is at nought; the exhaust shuts a little after it, the inlet opens a little before.
    let starts = -(open[0] + cam);
    let ends = PI + open[1] - cam;
    let whole = ends - starts;
    let shares = |theta: f64| ((theta - starts) / whole, (theta - (shut[0] - shut[1])) / shut[1]);

    let (mut p, mut q, mut fresh) = (EXHAUST.0, 0.0_f64, 0.0_f64);
    let mut hot = p * g.volume(starts) / (R * EXHAUST.1);
    let mut theta = starts;
    while theta < ends {
        let dt = STEP / omega;
        let next = theta + STEP;
        let (inn, out) = shares(theta + 0.5 * STEP);
        let (v0, v1) = (g.volume(theta), g.volume(next));
        let (ai, ae) = (area(inlet, inn), area(exhaust, out));
        let warm = p * v0 / (R * (fresh + hot).max(1e-9));
        // The exhaust valve as an orifice, secant in the pressure across it.
        let across = p - EXHAUST.0;
        let (density, t_out) =
            if across > 0.0 { (p / (R * warm), warm) } else { (EXHAUST.0 / (R * EXHAUST.1), EXHAUST.1) };
        let leak = ae * det::sqrt(2.0 * density / across.abs().max(KNEE));
        // The plug in the pipe, kg/s, and the cylinder's pressure, together over the step.
        let t_in = if q >= 0.0 { t0 } else { warm };
        let valve = if ai > 1e-9 { 1.0 / (ai * ai) } else { f64::INFINITY };
        let plug = dt * pipe / length;
        let drag = q.abs() * (valve + along) / (2.0 * rho);
        let spring = dt * GAMMA * R / v1;
        if valve.is_finite() {
            // q (1 + plug drag) + plug p' = q + plug p0;  p' (1 + spring t_out leak) − spring t_in q' = p r + spring t_out leak p_e
            let (a, b) = (1.0 + plug * drag, plug);
            let (c, d) = (-spring * t_in, 1.0 + spring * t_out * leak);
            let (e, f) = (q + plug * p0, p * det::pow(v0 / v1, GAMMA) + spring * t_out * leak * EXHAUST.0);
            let det = a * d - b * c;
            q = (e * d - b * f) / det;
            p = (a * f - c * e) / det;
        }
        let most = CHOKED * rho * ai * det::sqrt(GAMMA * R * t0);
        let choked = q.clamp(-most, most);
        p += spring * t_in * (choked - q);
        q = choked;
        let gone = leak * (p - EXHAUST.0);
        let total = (fresh + hot).max(1e-9);
        let part = fresh / total;
        if q >= 0.0 {
            fresh += q * dt;
        } else {
            (fresh, hot) = (fresh + q * dt * part, hot + q * dt * (1.0 - part));
        }
        if gone > 0.0 {
            (fresh, hot) = (fresh - gone * dt * part, hot - gone * dt * (1.0 - part));
        } else {
            hot -= gone * dt;
        }
        (fresh, hot) = (fresh.max(0.0), hot.max(0.0));
        theta = next;
    }
    fresh / (rho * g.swept())
}
