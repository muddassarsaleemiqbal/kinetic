//! Pitt and Peters's three-state dynamic inflow (§4.3), in wind axes.
//!
//! The induced inflow over the disc is `λ_i(r, ψ) = λ₀ + λ_1s r sin ψ + λ_1c r cos ψ`, with `ψ` from downstream and
//! everything over `Ω R`. In rotor time `τ = Ω t`:
//!
//! ```text
//! M dλ/dτ + V L(χ)⁻¹ λ = [C_T, −C_L, −C_M]ᵀ,   M = diag(128/75π, 16/45π, 16/45π),   V = diag(V_T, V_m, V_m)
//! ```
//!
//! with §4.3's antisymmetric `L(χ)` and its closed-form inverse, `χ = atan(μ / λ)` the wake's skew, `λ = λ_c + λ₀` the
//! whole inflow through the disc, `V_T = √(μ² + λ²)` and `V_m = (μ² + (λ + λ₀) λ) / V_T` (Pitt and Peters, *Vertica*
//! 5(1), 1981; Gaonkar and Peters 1986; Chen 1989). Here `−C_L` and `−C_M` are the thrust's first moments
//! `Σ dC_T r sin ψ` and `Σ dC_T r cos ψ`: more thrust on one side gives more inflow there.
//!
//! - **Integration:** Crank–Nicolson over each sub-interval with `K = V L⁻¹` frozen at its start (the spike's scheme);
//!   the `λ_1s` row is on its own and the `λ₀`–`λ_1c` pair is a 2×2, both solved exactly.
//! - **The vortex ring state:** in axial descent the `λ₀` row's mass flow is set so that its steady state is
//!   [`crate::wake::induced`]'s curve rather than momentum's, which it meets again at the windmill brake; forward
//!   speed hands it back to momentum by an advance ratio of 0.7 `λ_h`.
//! - **Slow rotors in strong winds:** past `μ = 0.8` the forcing fades out, gone by 1.2, and the states decay under
//!   their own `K`; momentum does not hold in reversed flow (the spike's defect 4).
//! - **The mass flow's own lag:** [`Inflow::step_about`] reads `V_T`, `V_m` and `χ` at a mean inflow the caller gives,
//!   the sub-interval's midpoint for the rotor; read at its start instead, AERO-06's time constant comes out 2 % short
//!   at 240 Hz.

#[cfg(test)]
mod tests;

use core::f64::consts::PI;

use kn_math::det;

use crate::wake;

/// `M₁₁ = 128 / 75π`.
pub const MASS_MEAN: f64 = 128.0 / (75.0 * PI);
/// `M₂₂ = M₃₃ = 16 / 45π`.
pub const MASS_HARMONIC: f64 = 16.0 / (45.0 * PI);
/// `15π / 64`, the skewed wake's coupling of the mean and the fore-and-aft inflow.
const SKEW: f64 = 15.0 * PI / 64.0;
/// The mass flow is never let below this, so a rotor starting from rest has a finite `K`.
const FLOOR: f64 = 1.0e-4;
/// The advance ratio over `λ_h` by which the vortex ring curve has given way to momentum.
const RING_SPEED: f64 = 0.7;
/// Advance ratios over which the forcing fades out.
const FADE: (f64, f64) = (0.8, 1.2);

/// The three inflow states `[λ₀, λ_1s, λ_1c]`, in wind axes.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Inflow {
    /// `[λ₀, λ_1s, λ_1c]`.
    pub states: [f64; 3],
}

impl Inflow {
    /// Advances the states by `dtau` of rotor time under `forcing = [C_T, Σ dC_T r sin ψ, Σ dC_T r cos ψ]`, at advance
    /// ratio `mu` and climb inflow `climb` (the axial air through the disc over `Ω R`, down positive).
    pub fn step(&mut self, forcing: [f64; 3], mu: f64, climb: f64, dtau: f64) {
        self.step_about(self.states[0], forcing, mu, climb, dtau);
    }

    /// As [`Inflow::step`], with the mass flow and the skew read at the mean inflow `about` (the sub-interval's
    /// midpoint, say) rather than at the states' present value.
    pub fn step_about(&mut self, about: f64, forcing: [f64; 3], mu: f64, climb: f64, dtau: f64) {
        let [l0, ls, lc] = self.states;
        let through = climb + about;
        let total = det::max(det::sqrt(mu * mu + through * through), FLOOR);
        let momentum = det::max((mu * mu + (through + about) * through) / total, FLOOR);
        let mean = ring(forcing[0], climb, mu, total);
        let chi = det::atan2(mu, through.abs());
        let x = det::tan(0.5 * det::min(chi, 0.5 * PI));
        let a = SKEW * x;
        let delta = 1.0 - (1.0 - SKEW * SKEW) * x * x;
        // K = V L(χ)⁻¹, rows scaled by V_T, V_m, V_m (§4.3's closed-form inverse).
        let k00 = mean * 2.0 * (1.0 - x * x) / delta;
        let k02 = mean * a / delta;
        let k11 = momentum / (2.0 * (1.0 + x * x));
        let k20 = -momentum * a / delta;
        let k22 = momentum / (2.0 * delta);
        let fade = 1.0 - smoothstep((mu - FADE.0) / (FADE.1 - FADE.0));
        let [ct, fs, fc] = forcing.map(|f| f * fade);
        let h = 0.5 * dtau;
        // λ_1s alone.
        let ls_next = ((MASS_HARMONIC - h * k11) * ls + dtau * fs) / (MASS_HARMONIC + h * k11);
        // [λ₀, λ_1c]: (M + h K) λ' = (M − h K) λ + dτ F.
        let r0 = (MASS_MEAN - h * k00) * l0 - h * k02 * lc + dtau * ct;
        let r2 = -h * k20 * l0 + (MASS_HARMONIC - h * k22) * lc + dtau * fc;
        let (a00, a02, a20, a22) = (MASS_MEAN + h * k00, h * k02, h * k20, MASS_HARMONIC + h * k22);
        let det2 = a00 * a22 - a02 * a20;
        self.states = [(r0 * a22 - a02 * r2) / det2, ls_next, (a00 * r2 - a20 * r0) / det2];
    }

    /// The induced inflow at radius fraction `r` and wind azimuth `psi`.
    #[must_use]
    pub fn at(&self, r: f64, psi: f64) -> f64 {
        let (sin, cos) = det::sin_cos(psi);
        self.states[0] + r * (self.states[1] * sin + self.states[2] * cos)
    }
}

/// The `λ₀` row's mass flow: momentum's `V_T`, or in near-axial descent the one whose steady state is the vortex ring
/// curve, `λ₀ = λ_h v(λ_c / λ_h)` with `λ_h = √(C_T / 2)`. The curve takes over between a descent of 0 and 0.25 `λ_h`
/// and hands back between 2 and 2.25 `λ_h` (where both agree), and gives way by an advance ratio of 0.7 `λ_h`; in climb
/// and hover momentum's own `V_T`, which moves with `λ₀`, keeps the inflow's time constant (AERO-06).
fn ring(thrust: f64, climb: f64, mu: f64, total: f64) -> f64 {
    if thrust <= 0.0 {
        return total;
    }
    let hover = det::sqrt(0.5 * thrust);
    let x = climb / hover;
    let curve = hover / det::max(wake::induced(x), FLOOR);
    let w = smoothstep(-x / 0.25) * smoothstep((x + 2.25) / 0.25) * (1.0 - smoothstep(mu / hover / RING_SPEED));
    det::max(w * curve + (1.0 - w) * total, FLOOR)
}

/// `3s² − 2s³` on `s` clamped to `[0, 1]`.
pub(crate) fn smoothstep(s: f64) -> f64 {
    let s = det::clamp(s, 0.0, 1.0);
    s * s * (3.0 - 2.0 * s)
}
