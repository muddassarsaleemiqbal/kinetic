//! The along and across series rows (`tyres-tracks-rail.md` §4.2; `docs/research/spikes/tyre-RESULTS.md`).
//!
//! Over a step `h`, `u` the carcass's deflection (tread base from rim), `F` the force on the wheel, `v_sr` the rim
//! point's slip velocity over the ground (the row's `J v`) and `v_t` the tread base's:
//!
//! ```text
//! carcass   F = k u₁ + c (u₁ − u₀) / h_e,          u̇ = v_t − v_sr
//! tread     v_t = −V_r σ(F) ≈ −V_r (σ₀ + S (F − F₀))      σ the brush's inverse, S its slope at F₀
//! row       v_sr + R F + b = 0,   R = D I + V_r S,   b = V_r (σ₀ − S F₀) − D k u₀,   D = 1 / (h_e k + c)
//! after     u₁ = (c u₀ + h_e F) / (h_e k + c)
//! ```
//!
//! In impulses `λ = h F` the row is `J v + (R / h) λ + b = 0`. Its coefficients are frozen from the last solved state
//! (a W-method, `docs/decisions.md` §15): taking `|v|` after the free motion folds the slope's pull into the tread
//! damper and the wheel creeps. At rest the tread damper is infinite and the row is the carcass spring, which holds at
//! exactly `F / k`. The force is bounded by the friction ellipse, `(F_x / μ_x)² + (F_y / μ_y)² ≤ (μ_s / μ_0 · F_z)²`.
//!
//! **The zero-order hold** (`tyres.md` §2.4). Along each axis the linear row relaxes with time constant
//! `τ = (c + 1 / (V_r S)) / k`; replacing `h` by `h_e = τ (e^{h/τ} − 1)` in the carcass terms makes the step exact for
//! a constant slip velocity (decay `e^{−h/τ}`), where backward Euler's `1 / (1 + h/τ)` was 0.4–6.5 % off in step steer.

use kn_units::{MetersPerSecond, Newtons, Seconds};

use super::{Carcass, CarcassStiffness};
use crate::brush::{Brush, Savkoor, Slip};

/// The friction ellipse bounding the tangential force: its semi-axes along and across.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Ellipse {
    /// `μ_s / μ_0 · μ_x F_z` and `μ_s / μ_0 · μ_y F_z`.
    pub semi: [Newtons; 2],
}

impl Ellipse {
    /// `force` held to the ellipse along its own direction (the radial projection; the solver's block may do better).
    #[must_use]
    pub fn hold(&self, force: [Newtons; 2]) -> [Newtons; 2] {
        let [ax, ay] = self.semi.map(Newtons::value);
        if !(ax > 0.0 && ay > 0.0) {
            return [Newtons::new(0.0); 2];
        }
        let r = libm::hypot(force[0].value() / ax, force[1].value() / ay);
        if r > 1.0 { [force[0] / r, force[1] / r] } else { force }
    }
}

/// One step's along and across rows of a tyre: `v_sr + R F + b = 0` with `F` the force on the wheel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeriesRows {
    /// The compliance `R`, in (m/s) per N: symmetric up to the axes' friction, positive definite.
    pub compliance: [[f64; 2]; 2],
    /// The bias `b`.
    pub bias: [MetersPerSecond; 2],
    /// The bound.
    pub bound: Ellipse,
    /// The effective step `h_e` per axis, for [`SeriesRows::finish`].
    pub held: [Seconds; 2],
    /// The gated transport speed `V_r` the rows were built at.
    pub speed: MetersPerSecond,
}

/// The zero-order hold's effective step `h_e = τ (e^{h/τ} − 1)` for time constant `τ` (`h` itself as `τ → ∞`).
#[must_use]
pub fn zero_order_hold(step: Seconds, constant: Seconds) -> Seconds {
    let (h, tau) = (step.value(), constant.value());
    if tau.is_nan() || tau <= 0.0 || !tau.is_finite() {
        return step;
    }
    let x = h / tau;
    // h (e^x − 1) / x, by its series where x is small.
    let f = if x < 1e-6 { 1.0 + 0.5 * x } else { libm::expm1(x) / x };
    Seconds::new(h * f)
}

impl SeriesRows {
    /// The rows for a step of `step`, from `carcass` (the last solved state), the brush and its load at this step,
    /// the sliding friction's law `savkoor`, and the gated transport speed `speed` ([`super::transport`]).
    #[must_use]
    pub fn build(
        carcass: &Carcass,
        stiffness: &CarcassStiffness,
        (brush, load): (&Brush, Newtons),
        savkoor: &Savkoor,
        speed: MetersPerSecond,
        step: Seconds,
    ) -> Self {
        let v = speed.value().abs();
        let f0 = carcass.force;
        let s = brush.slip_for(f0, load);
        let slope = brush.slip_slope(f0, load);
        let mut held = [step; 2];
        let mut d = [0.0; 2];
        for (i, (h, di)) in held.iter_mut().zip(d.iter_mut()).enumerate() {
            let (k, c, sii) = (pick(&stiffness.spring, i), pick(&stiffness.damper, i), diagonal(&slope, i));
            let tau = if v * sii > 0.0 && k > 0.0 { (c + 1.0 / (v * sii)) / k } else { f64::INFINITY };
            *h = zero_order_hold(step, Seconds::new(tau));
            let den = h.value() * k + c;
            *di = if den > 0.0 { 1.0 / den } else { 0.0 };
        }
        let r = [[d[0] + v * slope[0][0], v * slope[0][1]], [v * slope[1][0], d[1] + v * slope[1][1]]];
        let sf = [
            slope[0][0] * f0[0].value() + slope[0][1] * f0[1].value(),
            slope[1][0] * f0[0].value() + slope[1][1] * f0[1].value(),
        ];
        let sigma = [s.x, s.y];
        let bias = core::array::from_fn(|i| {
            let ku =
                stiffness.spring.get(i).copied().unwrap_or(0.0) * carcass.deflection.get(i).map_or(0.0, |u| u.value());
            let (di, si, sfi) = (pick(&d, i), pick(&sigma, i), pick(&sf, i));
            MetersPerSecond::new(v * (si - sfi) - di * ku)
        });
        let ratio = savkoor.ratio(carcass.slip_speed);
        let fz = load.value().max(0.0);
        let bound = Ellipse { semi: brush.friction.map(|m| Newtons::new(ratio * m * fz)) };
        Self { compliance: r, bias, bound, held, speed: MetersPerSecond::new(v) }
    }

    /// Gives the tread its own slip `slip` (camber, ply-steer and conicity as equivalent slip, `crate::load`): it
    /// then carries `B(σ + slip)`, so its slip velocity is `−V_r (σ(F) − slip)` and the bias falls by `V_r slip`. At
    /// rest it does nothing: camber thrust needs rolling.
    pub fn offset(&mut self, slip: Slip) {
        let v = self.speed.value();
        self.bias = [self.bias[0] - MetersPerSecond::new(v * slip.x), self.bias[1] - MetersPerSecond::new(v * slip.y)];
    }

    /// The force these rows give for the rim's slip velocity `slip` with no other row coupled to them, held to the
    /// ellipse: `F = −R⁻¹ (v_sr + b)`. For a wheel moved by a prescribed motion (the relaxation tests), and for a
    /// solver's first guess.
    #[must_use]
    pub fn force_at(&self, slip: [MetersPerSecond; 2]) -> [Newtons; 2] {
        let [[a, b], [c, d]] = self.compliance;
        let det = a * d - b * c;
        if det.is_nan() || det <= 0.0 || !det.is_finite() {
            return [Newtons::new(0.0); 2];
        }
        let r = [slip[0].value() + self.bias[0].value(), slip[1].value() + self.bias[1].value()];
        let f = [-(d * r[0] - b * r[1]) / det, -(-c * r[0] + a * r[1]) / det];
        self.bound.hold(f.map(Newtons::new))
    }

    /// The carcass after the step, from the force `force` the solver found and the rim's slip speed `slip_speed`.
    pub fn finish(
        &self,
        carcass: &mut Carcass,
        stiffness: &CarcassStiffness,
        force: [Newtons; 2],
        slip_speed: MetersPerSecond,
    ) {
        for (i, u) in carcass.deflection.iter_mut().enumerate() {
            let (k, c) = (pick(&stiffness.spring, i), pick(&stiffness.damper, i));
            let h = self.held.get(i).map_or(0.0, |h| h.value());
            let f = force.get(i).map_or(0.0, |f| f.value());
            let den = h * k + c;
            if den > 0.0 {
                *u = kn_units::Meters::new((c * u.value() + h * f) / den);
            }
        }
        carcass.force = force;
        carcass.slip_speed = slip_speed.abs();
    }
}

/// `a[i]`, zero past its end.
fn pick(a: &[f64; 2], i: usize) -> f64 {
    a.get(i).copied().unwrap_or(0.0)
}

/// `m[i][i]`, zero past its end.
fn diagonal(m: &[[f64; 2]; 2], i: usize) -> f64 {
    m.get(i).and_then(|r| r.get(i)).copied().unwrap_or(0.0)
}
