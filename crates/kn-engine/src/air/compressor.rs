//! The compressor map by geometric similarity (`machines-engines.md` §2.3; Moraal & Kolmanovsky 1999; Guzzella &
//! Onder 2010, §2.6): one non-dimensional speed line scaled by the wheel's exducer diameter `D`, so a wheel stretched
//! by a millimetre gives a consistent map with no hand-made table.
//!
//! ```text
//! Φ = ṁ / (ρ₁ (π/4) D² U),   U = ω D / 2,   Ψ = c_p T₁ (Π^((γ−1)/γ) − 1) / (½ U²)
//! Φ ≥ Φ_s:  Ψ = Ψ_p (1 − ((Φ − Φ_s) / (Φ_ch − Φ_s))²)                 (to zero head at choke)
//! 0 ≤ Φ < Φ_s:  Ψ = Ψ₀ + H (1 + 1.5 x − 0.5 x³),  x = 2Φ/Φ_s − 1,  H = (Ψ_p − Ψ₀)/2  (Moore & Greitzer 1986)
//! Φ < 0:   Ψ = Ψ₀ + H (Φ/Φ_s)²                                         (reversed flow as a resistance)
//! η = η_max (1 − ((Φ − Φ_opt) / (Φ_ch − Φ_opt))²),  at least 0.3
//! T₂ = T₁ (1 + (Π^((γ−1)/γ) − 1) / η),   P_c = ṁ c_p (T₂ − T₁)
//! ```
//!
//! The peak of the speed line is the surge line (Greitzer 1976: with a large plenum, flow left of the peak is
//! unstable). The air path runs the stage in Greitzer's large-`B` limit: the duct's flow sits on a stable branch,
//! forward right of the peak or reversed, and jumps between them (`air::path`); the cubic between is crossed in a
//! jump, never dwelt on. The shape's numbers (`Ψ_p` 1.30, `Ψ₀`
//! 0.90, `Φ_s` 0.09, `Φ_ch` 0.30, `Φ_opt` 0.17, `η_max` 0.76) are estimates of a typical automotive centrifugal stage,
//! not a published map.

use core::f64::consts::PI;

use kn_math::det;

use crate::gas::{CP_AIR, GAMMA_AIR, R};

/// The slowest tip speed the map is read at, m/s.
const SLOW_TIP: f64 = 5.0;

/// A compressor stage.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Compressor {
    /// Exducer diameter, m.
    pub diameter: f64,
    /// Head coefficient at the surge line.
    pub psi_peak: f64,
    /// Head coefficient at zero flow.
    pub psi_shutoff: f64,
    /// Flow coefficient at the surge line.
    pub phi_surge: f64,
    /// Flow coefficient at choke.
    pub phi_choke: f64,
    /// Flow coefficient of best efficiency.
    pub phi_best: f64,
    /// Best isentropic efficiency.
    pub eta_max: f64,
}

/// A point on the map.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CompressorPoint {
    /// Pressure ratio.
    pub ratio: f64,
    /// `dΠ/dṁ`, 1/(kg/s).
    pub slope: f64,
    /// Outlet temperature, K.
    pub outlet: f64,
    /// Absorbed power, W.
    pub power: f64,
    /// Flow coefficient.
    pub phi: f64,
}

impl Compressor {
    /// The typical stage at exducer diameter `diameter`.
    #[must_use]
    pub const fn typical(diameter: f64) -> Self {
        Self {
            diameter,
            psi_peak: 1.30,
            psi_shutoff: 0.90,
            phi_surge: 0.09,
            phi_choke: 0.30,
            phi_best: 0.17,
            eta_max: 0.76,
        }
    }

    /// The same stage with its blades eaten by dust, 0 new to 1: their leading edges blunt and their tips' gap wide, it gives a fifth less
    /// head and wastes a quarter of what it did well (estimates).
    #[must_use]
    pub fn eroded(self, worn: f64) -> Self {
        let [head, best] = [1.0 - 0.2 * worn.clamp(0.0, 1.0), 1.0 - 0.25 * worn.clamp(0.0, 1.0)];
        Self {
            psi_peak: self.psi_peak * head,
            psi_shutoff: self.psi_shutoff * head,
            eta_max: self.eta_max * best,
            ..self
        }
    }

    /// `Ψ(Φ)` and `dΨ/dΦ`.
    fn head(&self, phi: f64) -> (f64, f64) {
        let h = 0.5 * (self.psi_peak - self.psi_shutoff);
        if phi >= self.phi_choke {
            // Past choke: on along the line's slope at choke.
            let slope = -2.0 * self.psi_peak / (self.phi_choke - self.phi_surge);
            (slope * (phi - self.phi_choke), slope)
        } else if phi >= self.phi_surge {
            let span = self.phi_choke - self.phi_surge;
            let y = (phi - self.phi_surge) / span;
            (self.psi_peak * (1.0 - y * y), -2.0 * self.psi_peak * y / span)
        } else if phi >= 0.0 {
            let x = 2.0 * phi / self.phi_surge - 1.0;
            (self.psi_shutoff + h * (1.0 + 1.5 * x - 0.5 * x * x * x), h * (1.5 - 1.5 * x * x) * 2.0 / self.phi_surge)
        } else {
            // Reversed flow through the stage as a resistance (Gravdahl & Egeland 1999, §2.4).
            let y = phi / self.phi_surge;
            (self.psi_shutoff + h * y * y, 2.0 * h * y / self.phi_surge)
        }
    }

    /// Efficiency at `phi`.
    fn efficiency(&self, phi: f64) -> f64 {
        let y = (phi - self.phi_best) / (self.phi_choke - self.phi_best);
        (self.eta_max * (1.0 - y * y)).max(0.3)
    }

    /// The flow at pressure ratio `ratio` on the forward branch right of the surge line (`reversed` false) or on the
    /// reversed-flow branch (`reversed` true), kg/s; `None` where that branch does not reach `ratio` (above the surge
    /// line's peak going forward, below the shut-off head reversed).
    #[must_use]
    pub fn flow_at(&self, ratio: f64, reversed: bool, omega: f64, p1: f64, t1: f64) -> Option<f64> {
        let tip = (0.5 * omega * self.diameter).max(SLOW_TIP);
        let scale = p1 / (R * t1) * 0.25 * PI * self.diameter * self.diameter * tip;
        let a = 0.5 * tip * tip / (CP_AIR * t1);
        let psi = (det::pow(ratio.max(1e-3), (GAMMA_AIR - 1.0) / GAMMA_AIR) - 1.0) / a;
        let phi = if reversed {
            let h = 0.5 * (self.psi_peak - self.psi_shutoff);
            if psi < self.psi_shutoff {
                return None;
            }
            -self.phi_surge * det::sqrt((psi - self.psi_shutoff) / h)
        } else if psi > self.psi_peak {
            return None;
        } else if psi >= 0.0 {
            self.phi_surge + (self.phi_choke - self.phi_surge) * det::sqrt(1.0 - psi / self.psi_peak)
        } else {
            let slope = -2.0 * self.psi_peak / (self.phi_choke - self.phi_surge);
            self.phi_choke + psi / slope
        };
        Some(phi * scale)
    }

    /// The pressure ratios of the surge line's peak and of zero flow at `omega` and inlet temperature `t1`.
    #[must_use]
    pub fn limits(&self, omega: f64, t1: f64) -> (f64, f64) {
        let tip = (0.5 * omega * self.diameter).max(SLOW_TIP);
        let a = 0.5 * tip * tip / (CP_AIR * t1);
        let k = GAMMA_AIR / (GAMMA_AIR - 1.0);
        (det::pow(1.0 + a * self.psi_peak, k), det::pow(1.0 + a * self.psi_shutoff, k))
    }

    /// The map at mass flow `flow` (kg/s), shaft speed `omega` (rad/s) and inlet `(p1, t1)`.
    #[must_use]
    pub fn point(&self, flow: f64, omega: f64, p1: f64, t1: f64) -> CompressorPoint {
        let tip = (0.5 * omega * self.diameter).max(SLOW_TIP);
        let rho = p1 / (R * t1);
        let scale = rho * 0.25 * PI * self.diameter * self.diameter * tip;
        let phi = flow / scale;
        let (psi, dpsi) = self.head(phi);
        let k = GAMMA_AIR / (GAMMA_AIR - 1.0);
        let a = 0.5 * tip * tip / (CP_AIR * t1);
        let base = (1.0 + a * psi).max(1e-3);
        let ratio = det::pow(base, k);
        let slope = k * a * ratio / base * dpsi / scale;
        let rise = base - 1.0;
        let eta = self.efficiency(phi);
        let outlet = t1 * (1.0 + rise.max(0.0) / eta);
        let power = flow.abs() * CP_AIR * (outlet - t1);
        CompressorPoint { ratio, slope, outlet, power, phi }
    }
}
