//! Wind from the pressure field (`weather-synoptic.md` §2.3). The geostrophic wind balances the pressure gradient
//! against the Coriolis force, v_g = k̂ × ∇p / (ρ f) (Holton & Hakim 2013, §2.4); curvature turns it into the gradient
//! wind; friction slows the 10 m wind and backs it across the isobars toward low pressure (Stull 2017, ch. 10), more
//! over land than over sea. Vectors are (east, north).

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalsPerMeter, Radians};

/// The Earth's rotation rate, rad/s (IERS).
pub const EARTH_ROTATION: f64 = 7.292_115_9e-5;

/// The least Coriolis parameter, 1/s, so the wind stays finite near the equator.
const CORIOLIS_FLOOR: f64 = 1.5e-5;

/// The 10 m wind's share of the gradient wind and its backing toward low pressure: over open sea, then smooth land.
const SEA: (f64, f64) = (0.78, 12.0);
const LAND: (f64, f64) = (0.55, 25.0);

/// A horizontal wind.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wind {
    /// Toward the east.
    pub east: MetersPerSecond,
    /// Toward the north.
    pub north: MetersPerSecond,
}

impl Wind {
    /// Its speed.
    #[must_use]
    pub fn speed(&self) -> MetersPerSecond {
        MetersPerSecond::new(det::hypot(self.east.value(), self.north.value()))
    }

    /// The direction it blows toward, clockwise from north.
    #[must_use]
    pub fn toward(&self) -> Radians {
        Radians::new(det::atan2(self.east.value(), self.north.value()))
    }

    /// Turned counterclockwise (seen from above) by `angle`.
    #[must_use]
    pub fn turned(&self, angle: Radians, scale: f64) -> Self {
        let (sin, cos) = det::sin_cos(angle.value());
        let (east, north) = (self.east.value(), self.north.value());
        Self {
            east: MetersPerSecond::new(scale * (cos * east - sin * north)),
            north: MetersPerSecond::new(scale * (sin * east + cos * north)),
        }
    }
}

/// A horizontal pressure gradient, pointing toward higher pressure.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Gradient {
    /// Its eastward part.
    pub east: PascalsPerMeter,
    /// Its northward part.
    pub north: PascalsPerMeter,
}

/// The Coriolis parameter f = 2Ω sin φ at `latitude`, kept at least 1.5e-5 1/s in size with its hemisphere's sign,
/// so the geostrophic wind stays finite on a map near the equator and is exact away from it.
#[must_use]
pub fn coriolis(latitude: Radians) -> f64 {
    let f = 2.0 * EARTH_ROTATION * det::sin(latitude.value());
    let size = f.abs().max(CORIOLIS_FLOOR);
    if latitude.value() < 0.0 { -size } else { size }
}

/// The geostrophic wind over `gradient` in air of `density` at `latitude`: along the isobars, low pressure on the left
/// in the northern hemisphere.
#[must_use]
pub fn geostrophic(gradient: Gradient, density: KilogramsPerCubicMeter, latitude: Radians) -> Wind {
    let scale = 1.0 / (density.value().max(1e-3) * coriolis(latitude));
    Wind {
        east: MetersPerSecond::new(-scale * gradient.north.value()),
        north: MetersPerSecond::new(scale * gradient.east.value()),
    }
}

/// The gradient wind for a geostrophic speed `geostrophic` on isobars curved with `radius` (positive round a low,
/// negative round a high) at `latitude`: v = 2 v_g / (1 + √(1 + 4 v_g / (f R))), the root held real round a high
/// (Holton & Hakim 2013, §3.2.5).
#[must_use]
pub fn gradient_wind(geostrophic: MetersPerSecond, radius: Meters, latitude: Radians) -> MetersPerSecond {
    let (speed, f, r) = (geostrophic.value(), coriolis(latitude).abs(), radius.value());
    if !r.is_finite() || r == 0.0 {
        return geostrophic;
    }
    let inside = (1.0 + 4.0 * speed / (f * r)).max(0.0);
    MetersPerSecond::new(2.0 * speed / (1.0 + det::sqrt(inside)))
}

/// The 10 m wind under a gradient wind `aloft`, where `sea` is the share of open sea upwind (1 at sea, 0 well
/// inland): slowed and backed toward low pressure, the two blended by that share.
#[must_use]
pub fn surface(aloft: Wind, sea: f64, latitude: Radians) -> Wind {
    let sea = sea.clamp(0.0, 1.0);
    let share = sea * SEA.0 + (1.0 - sea) * LAND.0;
    let backing = (sea * SEA.1 + (1.0 - sea) * LAND.1).to_radians();
    let sign = if latitude.value() < 0.0 { -1.0 } else { 1.0 };
    aloft.turned(Radians::new(sign * backing), share)
}
