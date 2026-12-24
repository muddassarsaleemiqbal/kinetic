//! The turbine and the turbocharger's rotor (`machines-engines.md` §2.3; Watson & Janota 1982, ch. 5; Guzzella & Onder
//! 2010, §2.6):
//!
//! ```text
//! ṁ_t = A_t(u_vgt) p₃ / √(R T₃) · Ψ(p₄/p₃, γ_e)                  (a nozzle; `gas::orifice`)
//! c_s = √(2 c_p,e T₃ (1 − (p₄/p₃)^((γ_e−1)/γ_e))),   BSR = U_t / c_s
//! η_t = η_max (1 − ((BSR − BSR_opt) / BSR_opt)²),   at least 0
//! P_t = ṁ_t c_p,e T₃ η_t (1 − (p₄/p₃)^((γ_e−1)/γ_e))
//! J_tc ω dω/dt = P_t − P_c − b (μ/μ_ref)^0.3 ω²
//! ```
//!
//! `BSR_opt` 0.7 and `η_max` 0.72 are Watson & Janota's typical radial-turbine values (from memory, to verify). A
//! variable-geometry turbine's vanes open its area from 30 % to 100 %; a wastegate bypasses the wheel.

use kn_math::det;

use crate::gas::{self, CP_EXHAUST, GAMMA_EXHAUST};

/// The slowest shaft speed power is read at, rad/s: below it the turbine's torque, not its power, is held, so a
/// stopped rotor starts (`η ∝ BSR` near rest, so `P/ω` stays finite).
const SPIN: f64 = 50.0;

/// A turbine stage.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Turbine {
    /// Wheel diameter, m.
    pub diameter: f64,
    /// Effective nozzle area fully open, m².
    pub area: f64,
    /// True for variable geometry (`u_vgt` sets the area); false for a fixed housing.
    pub variable: bool,
    /// Effective wastegate area fully open, m² (0 for none).
    pub wastegate: f64,
    /// Best efficiency.
    pub eta_max: f64,
    /// Best blade speed ratio.
    pub bsr_best: f64,
}

/// The turbine's flows and power.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurbinePoint {
    /// Flow through the wheel, kg/s.
    pub wheel: f64,
    /// Flow through the wastegate, kg/s.
    pub bypass: f64,
    /// Power to the shaft, W.
    pub power: f64,
}

impl Turbine {
    /// The open area at vane position `u_vgt` (ignored for a fixed housing), m².
    #[must_use]
    pub fn open_area(&self, u_vgt: f64) -> f64 {
        if self.variable { self.area * (0.3 + 0.7 * u_vgt.clamp(0.0, 1.0)) } else { self.area }
    }

    /// The flows and power at `(p3, t3)` into `p4`, shaft speed `omega`, vanes `u_vgt` and wastegate `u_wg`.
    #[must_use]
    pub fn point(&self, p3: f64, t3: f64, p4: f64, omega: f64, u_vgt: f64, u_wg: f64) -> TurbinePoint {
        // Wheel and wastegate stand between the same two pressures: what a square metre lets through is one number.
        let passes = gas::orifice(1.0, p3, t3, p4, t3, GAMMA_EXHAUST).max(0.0);
        let (wheel, bypass) =
            (self.open_area(u_vgt).max(0.0) * passes, self.wastegate.max(0.0) * u_wg.clamp(0.0, 1.0) * passes);
        let expansion = if p3 > p4 { 1.0 - det::pow(p4 / p3, (GAMMA_EXHAUST - 1.0) / GAMMA_EXHAUST) } else { 0.0 };
        let spouting = det::sqrt(2.0 * CP_EXHAUST * t3 * expansion);
        let power = if spouting > 1.0 {
            let bsr = 0.5 * omega.max(SPIN) * self.diameter / spouting;
            let y = (bsr - self.bsr_best) / self.bsr_best;
            let eta = (self.eta_max * (1.0 - y * y)).max(0.0);
            wheel * CP_EXHAUST * t3 * eta * expansion
        } else {
            0.0
        };
        TurbinePoint { wheel, bypass, power }
    }
}

/// The rotor's inertia and bearing loss.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rotor {
    /// Polar inertia, kg·m².
    pub inertia: f64,
    /// Bearing loss coefficient with warm oil, W/(rad/s)².
    pub loss: f64,
}

impl Rotor {
    /// A rotor scaled from the compressor wheel `diameter` (m), with a wheel and shaft's inertia as `8 × 10⁻⁵
    /// (D / 60 mm)⁵` kg·m² and a bearing loss of 0.5 kW at 100,000 rpm for a 60 mm wheel, scaling as `D³`: both
    /// estimates (typical heavy-duty turbochargers; no published table in hand).
    #[must_use]
    pub fn scaled(diameter: f64) -> Self {
        let s = diameter / 0.060;
        let w = 100_000.0 * core::f64::consts::PI / 30.0;
        Self { inertia: 8e-5 * s * s * s * s * s, loss: 500.0 * s * s * s / (w * w) }
    }

    /// Steps `omega` over `dt` with turbine power `p_t`, compressor power `p_c` and the bearing loss multiplied by
    /// `bearing` (the oil's viscosity ratio to the 0.3, and a starvation rise). Implicit in the loss; never below zero.
    #[must_use]
    pub fn step(&self, omega: f64, dt: f64, p_t: f64, p_c: f64, bearing: f64) -> f64 {
        let w = omega.max(SPIN);
        let accel = (p_t - p_c) / (self.inertia * w);
        let damping = self.loss * bearing / self.inertia;
        ((omega + dt * accel) / (1.0 + dt * damping)).max(0.0)
    }
}
