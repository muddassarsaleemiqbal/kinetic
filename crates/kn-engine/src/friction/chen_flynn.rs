//! Chen–Flynn friction mean effective pressure (Chen & Flynn 1965, SAE 650733; Heywood 2018, §13.6), with the oil's
//! viscosity and a boundary-lubrication rise at low piston speed (Shayler, Leong & Murphy 2005, SAE 2005-01-1653):
//!
//! ```text
//! FMEP = (C_0 + C_p p_max + C_v1 S̄_p + C_v2 S̄_p²) · (μ / μ_ref)^0.30 · f_Stribeck(S̄_p)
//! f_Stribeck = 1 + 0.3 / (1 + (S̄_p / 1 m/s)²)
//! ```
//!
//! The coefficients are `machines-engines.md` §3.3's (`C_0` 0.45 bar petrol, 0.65 bar diesel; `C_p` 0.005; `C_v1` 0.09
//! bar·s/m; `C_v2` 0.0009 bar·s²/m²). The Stribeck factor's form and its 1 m/s scale are an estimate that gives the
//! design's "about 1.3×" at cranking and under 1 % above 10 m/s.

use kn_math::det;

/// The viscosity exponent (Shayler et al. 2005).
const VISCOSITY_EXPONENT: f64 = 0.30;

/// Chen–Flynn's coefficients, in SI.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChenFlynn {
    /// Constant term, Pa.
    pub c0: f64,
    /// Peak-pressure term, dimensionless.
    pub cp: f64,
    /// Linear piston-speed term, Pa·s/m.
    pub cv1: f64,
    /// Quadratic piston-speed term, Pa·s²/m².
    pub cv2: f64,
}

impl ChenFlynn {
    /// The design's diesel defaults.
    #[must_use]
    pub const fn diesel() -> Self {
        Self { c0: 0.65e5, cp: 0.005, cv1: 0.09e5, cv2: 0.0009e5 }
    }

    /// The design's petrol defaults.
    #[must_use]
    pub const fn petrol() -> Self {
        Self { c0: 0.45e5, cp: 0.005, cv1: 0.09e5, cv2: 0.0009e5 }
    }

    /// The warm curve, Pa, at peak pressure `p_max` (Pa) and mean piston speed `sp` (m/s).
    #[must_use]
    pub fn base(&self, p_max: f64, sp: f64) -> f64 {
        self.c0 + self.cp * p_max + self.cv1 * sp + self.cv2 * sp * sp
    }

    /// FMEP, Pa, with the oil at `viscosity_ratio = μ / μ_ref`.
    #[must_use]
    pub fn fmep(&self, p_max: f64, sp: f64, viscosity_ratio: f64) -> f64 {
        let stribeck = 1.0 + 0.3 / (1.0 + sp * sp);
        self.base(p_max, sp) * det::pow(viscosity_ratio.max(1e-3), VISCOSITY_EXPONENT) * stribeck
    }
}
