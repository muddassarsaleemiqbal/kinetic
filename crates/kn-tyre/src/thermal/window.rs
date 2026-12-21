//! The compound's grip window (`tyres.md` §4.1). Grosch (1963) showed rubber's friction is one viscoelastic master
//! curve in sliding speed shifted by temperature (WLF): at a fixed speed, friction rises to a plateau and falls past it.
//! The window is that bell in temperature, read at `T_eff = 0.7 T_s + 0.3 T_c`:
//!
//! ```text
//! λ_T = 1                                                   T_low ≤ T ≤ T_high
//! λ_T = λ_min + (1 − λ_min) exp(−((T − T_edge) / w)²)       outside, T_edge the nearer edge
//! ```
//!
//! The windows are the design's; the floor `λ_min` and width `w` are §172's estimates.

use kn_units::Kelvin;

/// A compound's grip window.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct GripWindow {
    /// The window's lower edge, °C.
    pub low: f64,
    /// The window's upper edge, °C.
    pub high: f64,
    /// The fall's width, K.
    pub width: f64,
    /// The grip far outside, `λ_min`.
    pub floor: f64,
}

impl GripWindow {
    /// Summer road: 15–95 °C.
    pub const SUMMER: Self = Self::new(15.0, 95.0);
    /// Winter, siped: −25–45 °C.
    pub const WINTER: Self = Self::new(-25.0, 45.0);
    /// All-season: −5–85 °C.
    pub const ALL_SEASON: Self = Self::new(-5.0, 85.0);
    /// Off-the-road, cut-resistant: 0–80 °C.
    pub const OTR: Self = Self::new(0.0, 80.0);
    /// Track slick: 75–110 °C.
    pub const SLICK: Self = Self::new(75.0, 110.0);

    /// A window from `low` to `high` °C, falling over 30 K to 0.55.
    #[must_use]
    pub const fn new(low: f64, high: f64) -> Self {
        Self { low, high, width: 30.0, floor: 0.55 }
    }

    /// The grip multiplier at `t`.
    #[must_use]
    pub fn grip(&self, t: Kelvin) -> f64 {
        let c = t.to_celsius();
        let off = if c < self.low {
            self.low - c
        } else if c > self.high {
            c - self.high
        } else {
            return 1.0;
        };
        let x = off / self.width.max(1e-9);
        self.floor + (1.0 - self.floor) * libm::exp(-x * x)
    }

    /// The wear multiplier `f_Twear`: one up to 20 K past the window's top, then doubling every 10 K (blistering).
    #[must_use]
    pub fn wear(&self, surface: Kelvin) -> f64 {
        let past = surface.to_celsius() - (self.high + 20.0);
        if past <= 0.0 { 1.0 } else { libm::exp2(past.min(200.0) / 10.0) }
    }
}
