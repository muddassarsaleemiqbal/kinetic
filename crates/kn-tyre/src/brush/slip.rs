//! The theoretical slip and, for telemetry only, its practical readings.

use kn_units::MetersPerSecond;

/// The smallest `|1 + κ|` the practical-to-theoretical conversion divides by (`tyres.md` §2.3), so a locked wheel
/// rolling backwards reads a large but finite slip.
const ONE_PLUS_KAPPA: f64 = 0.05;

/// The theoretical slip `σ = (σ_x, σ_y)`: the tread base's slip velocity over its rolling transport speed, positive
/// where the force it calls for is positive (drive, and a force to the left, `+y`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Slip {
    /// Along the wheel's heading.
    pub x: f64,
    /// Across it, to the left.
    pub y: f64,
}

impl Slip {
    /// No slip.
    pub const ZERO: Self = Self { x: 0.0, y: 0.0 };

    /// The slip from a practical slip ratio `κ` and slip angle's tangent `tan α` (Pacejka 2012, eq. 2.12):
    /// `σ_x = κ / (1 + κ)`, `σ_y = tan α / (1 + κ)`, `|1 + κ|` kept above 0.05.
    #[must_use]
    pub fn from_practical(kappa: f64, tan_alpha: f64) -> Self {
        let d = (1.0 + kappa).abs().max(ONE_PLUS_KAPPA);
        Self { x: kappa / d, y: tan_alpha / d }
    }

    /// A telemetry reading from the hub's forward and leftward speeds `v_x`, `v_y` and the rolling speed `ω r_e`:
    /// `κ = (v_r − v_x) / max(|v_x|, v_low)`, `tan α = −v_y / max(|v_x|, v_low)` (`tyres.md` §2.3). A solver never
    /// divides by speed: its slip comes from the carcass state (`crate::relax`).
    #[must_use]
    pub fn reading(v: [MetersPerSecond; 2], rolling: MetersPerSecond, low: MetersPerSecond) -> Self {
        let speed = v[0].value().abs().max(low.value().abs()).max(f64::MIN_POSITIVE);
        let kappa = (rolling.value() - v[0].value()) / speed;
        Self::from_practical(kappa, -v[1].value() / speed)
    }

    /// Its length `|σ|`.
    #[must_use]
    pub fn norm(self) -> f64 {
        libm::hypot(self.x, self.y)
    }
}
