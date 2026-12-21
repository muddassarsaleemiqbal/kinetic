//! The Dryden forming filters (§4.2; MIL-F-8785C, 1980, §3.7.2.2, with its own scale lengths), driven by unit white
//! noise of one-sided PSD 1 and discretised by the bilinear (Tustin) transform each step:
//!
//! - `H_u = σ_u √(2 L_u / π V) / (1 + τ_u s)`;
//! - `H_v = σ_v √(L_v / π V) (1 + √3 τ_v s) / (1 + τ_v s)²`, and `H_w` the same with `w`'s;
//! - `H_p = σ_w √(0.8 / V) (π / 4b)^(1/6) / (L_w^(1/3) (1 + 4b s / π V))`;
//! - `H_q = (s / V) / (1 + 4b s / π V) · H_w`, `H_r = −(s / V) / (1 + 3b s / π V) · H_v`.
//!
//! Sampled white noise of one-sided PSD 1 has variance `π / Δt` a sample, so its samples are unit Gaussians times
//! `√(π / Δt)`. The state is twelve numbers; with the step index it is all a save needs.

use kn_math::noise::gaussian;
use kn_units::{Meters, MetersPerSecond, Seconds};

use super::scales::Scales;

/// The slowest advection the filters take (§4.2), m/s, so a hovering or parked body still sees turbulence.
pub const SLOWEST: f64 = 2.0;

/// A second-order section `b(z) / a(z)`, `a₀` = 1, in transposed direct form II.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Section {
    b: [f64; 3],
    a: [f64; 2],
}

impl Section {
    /// The bilinear transform of `(n₀ + n₁ s + n₂ s²) / (d₀ + d₁ s + d₂ s²)` at step `dt`.
    fn tustin(n: [f64; 3], d: [f64; 3], dt: f64) -> Self {
        let k = 2.0 / dt;
        let z = |c: [f64; 3]| {
            let [c0, c1, c2] = c;
            [c0 + c1 * k + c2 * k * k, 2.0 * c0 - 2.0 * c2 * k * k, c0 - c1 * k + c2 * k * k]
        };
        let ([b0, b1, b2], [a0, a1, a2]) = (z(n), z(d));
        if a0 == 0.0 {
            return Self::default();
        }
        Self { b: [b0 / a0, b1 / a0, b2 / a0], a: [a1 / a0, a2 / a0] }
    }

    /// One step from `state` on input `x`.
    fn step(&self, state: &mut [f64; 2], x: f64) -> f64 {
        let [b0, b1, b2] = self.b;
        let [a1, a2] = self.a;
        let [s0, s1] = *state;
        let y = b0 * x + s0;
        *state = [b1 * x - a1 * y + s1, b2 * x - a2 * y];
        y
    }
}

/// The six filters' sections for one step's advection speed, span and scales.
struct Filters {
    u: Section,
    v: Section,
    w: Section,
    p: Section,
    q: Section,
    r: Section,
}

impl Filters {
    fn new(scales: &Scales, speed: f64, span: f64, dt: f64) -> Self {
        let pi = core::f64::consts::PI;
        let [lu, lv, lw] = scales.length.map(|l| kn_math::det::max(l.value(), 1e-3));
        let [su, sv, sw] = scales.sigma.map(MetersPerSecond::value);
        let gain = |sigma: f64, l: f64, two: f64| sigma * kn_math::det::sqrt(two * l / (pi * speed));
        let lateral = |sigma: f64, l: f64| {
            let tau = l / speed;
            let g = gain(sigma, l, 1.0);
            Section::tustin([g, g * kn_math::det::sqrt(3.0) * tau, 0.0], [1.0, 2.0 * tau, tau * tau], dt)
        };
        let b = kn_math::det::max(span, 1e-3);
        let gp = sw * kn_math::det::sqrt(0.8 / speed) * kn_math::det::pow(pi / (4.0 * b), 1.0 / 6.0)
            / kn_math::det::pow(lw, 1.0 / 3.0);
        let (tp, tr) = (4.0 * b / (pi * speed), 3.0 * b / (pi * speed));
        Self {
            u: Section::tustin([gain(su, lu, 2.0), 0.0, 0.0], [1.0, lu / speed, 0.0], dt),
            v: lateral(sv, lv),
            w: lateral(sw, lw),
            p: Section::tustin([gp, 0.0, 0.0], [1.0, tp, 0.0], dt),
            q: Section::tustin([0.0, 1.0 / speed, 0.0], [1.0, tp, 0.0], dt),
            r: Section::tustin([0.0, -1.0 / speed, 0.0], [1.0, tr, 0.0], dt),
        }
    }
}

/// One step's gusts in the body's wind axes: along, across and up the relative wind, and the angular rates.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Gusts {
    /// `(u_g, v_g, w_g)`, m/s.
    pub linear: [f64; 3],
    /// `(p_g, q_g, r_g)`, rad/s.
    pub angular: [f64; 3],
}

/// One body's Dryden filters' memory (§4.2): two numbers a filter.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DrydenState {
    memory: [[f64; 2]; 6],
}

impl DrydenState {
    /// The state at rest; a teleport resets to this.
    pub const REST: Self = Self { memory: [[0.0; 2]; 6] };

    /// One step of length `dt`, its noise keyed by `(world seed, body, step index)`: `speed` is the relative airspeed
    /// (held at 2 m/s or more), `span` the body's span for the angular gusts.
    pub fn step(
        &mut self,
        key: (u64, u64, u64),
        scales: &Scales,
        speed: MetersPerSecond,
        span: Meters,
        dt: Seconds,
    ) -> Gusts {
        let dt = dt.value();
        if dt <= 0.0 {
            return Gusts::default();
        }
        let f = Filters::new(scales, kn_math::det::max(speed.value(), SLOWEST), span.value(), dt);
        let scale = kn_math::det::sqrt(core::f64::consts::PI / dt);
        let (seed, body, step) = key;
        let n = |c: u64| gaussian(seed, body, step, c) * scale;
        let [mu, mv, mw, mp, mq, mr] = &mut self.memory;
        let u = f.u.step(mu, n(0));
        let v = f.v.step(mv, n(1));
        let w = f.w.step(mw, n(2));
        let p = f.p.step(mp, n(3));
        let q = f.q.step(mq, w);
        let r = f.r.step(mr, v);
        Gusts { linear: [u, v, w], angular: [p, q, r] }
    }
}

#[cfg(test)]
mod tests;
