//! The slider-crank geometry (Heywood 2018, §2.2): swept and clearance volumes, piston position, volume and its rate
//! with crank angle, and the mean piston speed.
//!
//! ```text
//! V_d = (π/4) B² S,   V_c = V_d / (r_c − 1),   r = S/2
//! x(θ) = r (1 − cos θ) + L − √(L² − r² sin² θ)          (piston travel from TDC)
//! V(θ) = V_c + (π/4) B² x(θ)
//! dV/dθ = (π/4) B² r sin θ (1 + r cos θ / √(L² − r² sin² θ))
//! S̄_p = S |ω| / π
//! ```

use core::f64::consts::PI;

use kn_math::det;
use kn_units::{CubicMeters, Meters, MetersPerSecond, RadiansPerSecond};

/// Two-stroke or four-stroke.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Cycle {
    /// One revolution a cycle (`n_R = 1`).
    TwoStroke,
    /// Two revolutions a cycle (`n_R = 2`).
    FourStroke,
}

impl Cycle {
    /// Revolutions a cycle, `n_R`.
    #[must_use]
    pub const fn revolutions(self) -> f64 {
        match self {
            Self::TwoStroke => 1.0,
            Self::FourStroke => 2.0,
        }
    }

    /// The cycle's length in crank angle, rad.
    #[must_use]
    pub const fn angle(self) -> f64 {
        2.0 * PI * self.revolutions()
    }
}

/// Why a specification is refused: the catalogue's real limits (`engines.md`, "Stretch and snap").
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpecError {
    /// Bore outside 40–200 mm.
    Bore,
    /// Stroke outside 40–230 mm, or stroke over bore outside 0.7–1.4.
    Stroke,
    /// Compression ratio outside 7–23.
    CompressionRatio,
    /// Cylinder count outside 1–16, or a layout that cannot hold it.
    Cylinders,
    /// Connecting rod shorter than 1.4 strokes or longer than 5.
    Rod,
}

/// One cylinder's slider-crank and the engine's cylinder count and cycle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Geometry {
    /// Bore `B`, m.
    pub bore: f64,
    /// Stroke `S`, m.
    pub stroke: f64,
    /// Connecting rod `L`, centre to centre, m.
    pub rod: f64,
    /// Compression ratio `r_c`.
    pub compression_ratio: f64,
    /// Cylinder count.
    pub cylinders: usize,
    /// Two- or four-stroke.
    pub cycle: Cycle,
}

impl Geometry {
    /// A geometry, checked against the catalogue's limits.
    ///
    /// # Errors
    /// The limit it breaks.
    pub fn new(
        bore: Meters,
        stroke: Meters,
        rod: Meters,
        compression_ratio: f64,
        cylinders: usize,
        cycle: Cycle,
    ) -> Result<Self, SpecError> {
        let (b, s, l) = (bore.value(), stroke.value(), rod.value());
        if !(0.040..=0.200).contains(&b) {
            return Err(SpecError::Bore);
        }
        if !(0.040..=0.230).contains(&s) || !(0.7..=1.4).contains(&(s / b)) {
            return Err(SpecError::Stroke);
        }
        if !(7.0..=23.0).contains(&compression_ratio) {
            return Err(SpecError::CompressionRatio);
        }
        if !(1..=16).contains(&cylinders) {
            return Err(SpecError::Cylinders);
        }
        if !(1.4 * s..=5.0 * s).contains(&l) {
            return Err(SpecError::Rod);
        }
        Ok(Self { bore: b, stroke: s, rod: l, compression_ratio, cylinders, cycle })
    }

    /// Crank radius `r = S/2`, m.
    #[must_use]
    pub fn crank(&self) -> f64 {
        0.5 * self.stroke
    }

    /// The cylinders' spacing along the crank, m: 1.2 bores, between a siamesed block's 1.15 and a wet-linered one's 1.3
    /// (`docs/design/builder-families.md`, the engine family's `k_s`).
    #[must_use]
    pub fn spacing(&self) -> f64 {
        1.2 * self.bore
    }

    /// Piston area `A_p`, m².
    #[must_use]
    pub fn piston_area(&self) -> f64 {
        0.25 * PI * self.bore * self.bore
    }

    /// Swept volume of one cylinder, m³.
    #[must_use]
    pub fn swept(&self) -> f64 {
        self.piston_area() * self.stroke
    }

    /// Clearance volume of one cylinder, m³.
    #[must_use]
    pub fn clearance(&self) -> f64 {
        self.swept() / (self.compression_ratio - 1.0)
    }

    /// The engine's displacement.
    #[must_use]
    pub fn displacement(&self) -> CubicMeters {
        CubicMeters::new(self.swept() * f64::from(u32::try_from(self.cylinders).unwrap_or(16)))
    }

    /// The cylinder count as a float.
    #[must_use]
    pub fn count(&self) -> f64 {
        f64::from(u32::try_from(self.cylinders).unwrap_or(16))
    }

    /// Piston travel from TDC at crank angle `theta` (rad from this cylinder's TDC), m.
    #[must_use]
    pub fn travel(&self, theta: f64) -> f64 {
        let r = self.crank();
        let (s, c) = det::sin_cos(theta);
        r * (1.0 - c) + self.rod - det::sqrt(self.rod * self.rod - r * r * s * s)
    }

    /// Cylinder volume at crank angle `theta`, m³.
    #[must_use]
    pub fn volume(&self, theta: f64) -> f64 {
        self.clearance() + self.piston_area() * self.travel(theta)
    }

    /// `dV/dθ` at crank angle `theta`, m³/rad.
    #[must_use]
    pub fn volume_rate(&self, theta: f64) -> f64 {
        let r = self.crank();
        let (s, c) = det::sin_cos(theta);
        let root = det::sqrt(self.rod * self.rod - r * r * s * s);
        self.piston_area() * r * s * (1.0 + r * c / root)
    }

    /// Mean piston speed at `omega`.
    #[must_use]
    pub fn piston_speed(&self, omega: RadiansPerSecond) -> MetersPerSecond {
        MetersPerSecond::new(self.stroke * omega.value().abs() / PI)
    }

    /// Wetted cylinder wall at crank angle `theta`: head and piston crown (`2 A_p`, flat-faced) plus the exposed liner
    /// `π B x(θ)` and the clearance height's liner, m².
    #[must_use]
    pub fn wall_area(&self, theta: f64) -> f64 {
        let deck = self.clearance() / self.piston_area();
        2.0 * self.piston_area() + PI * self.bore * (self.travel(theta) + deck)
    }
}
