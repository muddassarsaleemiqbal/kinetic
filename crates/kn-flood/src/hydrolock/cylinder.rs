//! A cylinder's slider-crank, the water it can hold and where the piston meets more.
//!
//! The piston is `s(θ) = r (1 − cos θ) + l − √(l² − r² sin² θ)` below top dead centre at crank angle `θ` from it,
//! with `r` half the stroke and `l` the rod's length between centres. With the crank pin, the gudgeon pin and the
//! crank's centre as a triangle, the piston's distance `d = r + l − s` from the crank's centre gives the angle back
//! by the law of cosines, `cos θ = (d² + r² − l²) / (2 d r)`. A crank torque `T` holds the piston against a force
//! `F = T / (ds/dθ)`, `ds/dθ = r sin θ (1 + r cos θ / √(l² − r² sin² θ))`, and the rod carries `F / cos φ`, with
//! `sin φ = r sin θ / l` (J. B. Heywood, *Internal Combustion Engine Fundamentals*, 1988).

use core::f64::consts::{FRAC_PI_4, PI};

use kn_math::det;
use kn_units::{CubicMeters, Meters, MetersToFourth, NewtonMeters, Newtons, Pascals, Radians};

/// A cylinder's bore, stroke, rod length between centres and compression ratio.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cylinder {
    /// The bore.
    pub bore: Meters,
    /// The stroke.
    pub stroke: Meters,
    /// The connecting rod's length between its centres.
    pub rod: Meters,
    /// The compression ratio, the whole volume over the clearance volume.
    pub compression: f64,
}

impl Cylinder {
    /// The piston's area.
    fn piston(&self) -> f64 {
        let b = self.bore.value();
        FRAC_PI_4 * b * b
    }

    /// The swept volume `V_d`.
    #[must_use]
    pub fn swept(&self) -> CubicMeters {
        CubicMeters::new(self.piston() * self.stroke.value())
    }

    /// The clearance volume `V_c = V_d / (r_c − 1)`, the most water a stroke can compress around.
    #[must_use]
    pub fn clearance(&self) -> CubicMeters {
        let ratio = (self.compression - 1.0).max(f64::MIN_POSITIVE);
        CubicMeters::new(self.swept().value() / ratio)
    }

    /// Whether `water` drawn in locks the cylinder on its compression stroke.
    #[must_use]
    pub fn locks(&self, water: CubicMeters) -> bool {
        water.value() > self.clearance().value()
    }

    /// The cylinder's volume at crank angle `angle` from top dead centre.
    #[must_use]
    pub fn volume(&self, angle: Radians) -> CubicMeters {
        let (r, l) = (0.5 * self.stroke.value(), self.rod.value());
        let (sin, cos) = det::sin_cos(angle.value());
        let s = r * (1.0 - cos) + l - det::sqrt((l * l - r * r * sin * sin).max(0.0));
        CubicMeters::new(self.clearance().value() + self.piston() * s)
    }

    /// The crank angle before top dead centre where the rising piston meets `water`, or `None` if the water fits in
    /// the clearance volume. Water that fills the whole cylinder stops it at bottom dead centre, `π`.
    #[must_use]
    pub fn stop(&self, water: CubicMeters) -> Option<Radians> {
        if !self.locks(water) {
            return None;
        }
        let (r, l) = (0.5 * self.stroke.value(), self.rod.value());
        let s = (water.value() - self.clearance().value()) / self.piston();
        if s >= 2.0 * r {
            return Some(Radians::new(PI));
        }
        let d = r + l - s;
        let cos = det::clamp((d * d + r * r - l * l) / (2.0 * d * r), -1.0, 1.0);
        Some(Radians::new(det::acos(cos)))
    }

    /// The force along the rod when a crank `torque` is held by the piston at crank angle `angle` from top dead
    /// centre; zero at the dead centres, where the crank has no lever.
    #[must_use]
    pub fn rod_force(&self, torque: NewtonMeters, angle: Radians) -> Newtons {
        let (r, l) = (0.5 * self.stroke.value(), self.rod.value());
        let (sin, cos) = det::sin_cos(angle.value());
        let root = det::sqrt((l * l - r * r * sin * sin).max(0.0));
        let lever = r * sin * (1.0 + if root > 0.0 { r * cos / root } else { 0.0 });
        if lever.abs() <= f64::EPSILON * r || root <= 0.0 {
            return Newtons::new(0.0);
        }
        let along = root / l;
        Newtons::new(torque.value() / lever / along)
    }
}

/// Euler's buckling load for a straight rod pinned at both ends, `P = π² E I / L²`, from its modulus, its section's
/// least second moment and its length (S. P. Timoshenko and J. M. Gere, *Theory of Elastic Stability*, 1961).
#[must_use]
pub fn buckling(modulus: Pascals, second_moment: MetersToFourth, length: Meters) -> Newtons {
    let l = length.value();
    if l <= 0.0 {
        return Newtons::new(f64::INFINITY);
    }
    Newtons::new(PI * PI * modulus.value() * second_moment.value() / (l * l))
}
