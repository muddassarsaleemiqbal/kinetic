//! The oil and the internal pump.
//!
//! - **Viscosity** (ASTM D341; Walther 1931): `log₁₀ log₁₀(ν + 0.7) = A − B log₁₀ T`, `ν` in mm²/s, fitted through a
//!   grade's kinematic viscosities at 40 °C and 100 °C. Typical published product values: a 15W-40 heavy-duty diesel
//!   oil 110 and 14.8 mm²/s, a 5W-30 68 and 11.5 mm²/s (measured ones: 105.1 and 13.65 for a 15W-40, 66.8 and
//!   11.7 for a 0W-30, Anton Paar's wiki, whose curves the fit follows, `friction/tests.rs`; the middles of SAE J300's 100 °C bands, 12.5–16.3 and
//!   9.3–12.5, with a viscosity index near 140 and 165; estimates for a "typical" oil, not one product). The 15W-40 fit
//!   gives about 7.7 Pa·s at −20 °C, against J300's cranking limit of 7.0 Pa·s at −20 °C for a 15W oil (a cold
//!   cranking simulator figure, reproduced from memory; to verify). Density 880 kg/m³ at 15 °C, falling 0.065 % a
//!   kelvin (those two oils': 882 and 853, and 0.07 %).
//! - **The pump** (`machines-engines.md` §5): a positive-displacement gear pump, `Q = D ω`, into the gallery and
//!   bearings, whose clearances are laminar, so `p = Q μ / G`, capped by the relief valve. The engine sizes `D/G` so
//!   warm oil at rated speed sits just under the relief setting.

use kn_math::det;

/// Reference temperature for the viscosity ratio in friction: warm oil, 90 °C.
pub const WARM: f64 = 363.15;

/// An oil grade's Walther fit.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct OilGrade {
    /// Walther's `A`.
    a: f64,
    /// Walther's `B`.
    b: f64,
    /// Density at 15 °C, kg/m³.
    density: f64,
}

/// `log₁₀ log₁₀(ν + 0.7)`.
fn walther(nu: f64) -> f64 {
    det::log10(det::log10(nu + 0.7))
}

impl OilGrade {
    /// The fit through `nu40` and `nu100` (mm²/s).
    #[must_use]
    pub fn fit(nu40: f64, nu100: f64) -> Self {
        let (t1, t2) = (det::log10(313.15), det::log10(373.15));
        let (y1, y2) = (walther(nu40), walther(nu100));
        let b = (y1 - y2) / (t2 - t1);
        Self { a: y1 + b * t1, b, density: 880.0 }
    }

    /// A typical 15W-40.
    #[must_use]
    pub fn sae_15w40() -> Self {
        Self::fit(110.0, 14.8)
    }

    /// A typical 5W-30.
    #[must_use]
    pub fn sae_5w30() -> Self {
        Self::fit(68.0, 11.5)
    }

    /// Kinematic viscosity at `t` (K), mm²/s.
    #[must_use]
    pub fn kinematic(&self, t: f64) -> f64 {
        let y = self.a - self.b * det::log10(t.max(200.0));
        det::pow(10.0, det::pow(10.0, y)) - 0.7
    }

    /// Dynamic viscosity at `t` (K), Pa·s.
    #[must_use]
    pub fn dynamic(&self, t: f64) -> f64 {
        let rho = self.density * (1.0 - 6.5e-4 * (t - 288.15));
        1e-6 * self.kinematic(t) * rho
    }
}

/// The internal oil pump and its gallery.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct OilPump {
    /// Gallery pressure per crank speed per viscosity ratio, Pa/(rad/s): `D μ_ref / G`.
    pub gain: f64,
    /// Relief valve setting, Pa (gauge).
    pub relief: f64,
}

impl OilPump {
    /// A pump that gives `rated` (Pa gauge) at `omega` (rad/s) with warm oil, relieving at `relief`.
    #[must_use]
    pub fn sized(rated: f64, omega: f64, relief: f64) -> Self {
        Self { gain: rated / omega.max(1.0), relief }
    }

    /// Gallery pressure (gauge), Pa, at `omega` with the oil at `viscosity_ratio = μ / μ_warm` and `supply` in `[0, 1]`
    /// (1 a full sump and sound lines; 0 an empty sump or a cut line).
    #[must_use]
    pub fn pressure(&self, omega: f64, viscosity_ratio: f64, supply: f64) -> f64 {
        let p = self.gain * omega.max(0.0) * viscosity_ratio.max(0.0);
        p.min(self.relief) * supply.clamp(0.0, 1.0)
    }
}
