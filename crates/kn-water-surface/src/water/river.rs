//! A river reach (§2.1): a line of stations down the channel, each with its width, bed and water surface, and the
//! cross-section's mean velocity from Manning's equation `v = R_h^(2/3) S^(1/2) / n` (Manning 1891; Chow 1959 §5-6),
//! with the hydraulic radius of a rectangular section `R_h = W d / (W + 2d)`. Across the channel the speed follows
//! `v_max (1 − (2y / W)⁴)`, whose mean over the width is `0.8 v_max`, so `v_max = 1.25 v`.
//!
//! Over its banks a river runs on its [`Plain`] too, slower and shallower the farther out (`flood`).

use kn_math::DVec3;
use kn_units::Meters;

/// One station down a reach.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Station {
    /// Its centre in the horizontal plane `(x, z)`.
    pub at: [f64; 2],
    /// The channel's width between its banks.
    pub width: Meters,
    /// The bed's elevation.
    pub bed: Meters,
    /// The water surface's elevation.
    pub surface: Meters,
}

/// The land either side of a channel, which the river floods once it is over its banks.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Plain {
    /// The banks' height over the bed.
    pub banks: Meters,
    /// The land's rise away from the banks, m/m.
    pub rise: f64,
    /// Its Manning roughness, s/m^(1/3) (0.030 to 0.100 from short grass to brush; Chow 1959 table 5-6).
    pub roughness: f64,
}

/// A reach, its stations in downstream order.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reach {
    /// The stations, upstream first.
    pub stations: Vec<Station>,
    /// Manning's roughness, s/m^(1/3) (0.025 to 0.060 from smooth to rapids).
    pub roughness: f64,
    /// The bed's slope, m/m.
    pub slope: f64,
    /// The land it floods, or none where walls hold it.
    pub plain: Option<Plain>,
}

/// Manning's mean velocity in a rectangular channel `width` wide and `depth` deep.
#[must_use]
pub fn manning(width: Meters, depth: Meters, roughness: f64, slope: f64) -> f64 {
    let (w, d) = (width.value(), kn_math::det::max(depth.value(), 0.0));
    if w <= 0.0 || d <= 0.0 || roughness <= 0.0 {
        return 0.0;
    }
    let radius = w * d / (w + 2.0 * d);
    law(radius, roughness, slope)
}

/// Manning's equation at a hydraulic radius.
pub(super) fn law(radius: f64, roughness: f64, slope: f64) -> f64 {
    if radius <= 0.0 || roughness <= 0.0 {
        return 0.0;
    }
    kn_math::det::pow(radius, 2.0 / 3.0) * kn_math::det::sqrt(kn_math::det::max(slope, 0.0)) / roughness
}

/// The surface speed `aside` of the middle of a channel `width` wide, of its mean: `1.25 (1 − (2y/W)⁴)`, nothing past its banks.
pub(super) fn across(aside: f64, width: f64) -> f64 {
    let y = 2.0 * aside / width.max(1e-9);
    1.25 * kn_math::det::max(1.0 - y * y * y * y, 0.0)
}

impl Reach {
    /// The water surface and surface velocity at `(x, z)` if it lies in the channel, or on the land the river has
    /// flooded, between the first and last stations: the nearest segment's projection, its stations' values
    /// interpolated along it, the velocity along it downstream.
    #[must_use]
    pub fn at(&self, x: f64, z: f64) -> Option<(f64, DVec3)> {
        let mut best: Option<(f64, f64, DVec3)> = None;
        let last = self.stations.len().saturating_sub(2);
        for (n, pair) in self.stations.windows(2).enumerate() {
            let (Some(a), Some(b)) = (pair.first(), pair.get(1)) else { continue };
            let ([ax, az], [bx, bz]) = (a.at, b.at);
            let (ex, ez) = (bx - ax, bz - az);
            let length2 = ex * ex + ez * ez;
            if length2 <= 0.0 {
                continue;
            }
            let raw = ((x - ax) * ex + (z - az) * ez) / length2;
            if (n == 0 && raw < 0.0) || (n == last && raw > 1.0) {
                continue;
            }
            let s = kn_math::det::clamp(raw, 0.0, 1.0);
            let (px, pz) = (ax + s * ex, az + s * ez);
            let off = kn_math::det::hypot(x - px, z - pz);
            let mix = |f: fn(&Station) -> f64| f(a) + (f(b) - f(a)) * s;
            let width = mix(|t| t.width.value());
            let surface = mix(|t| t.surface.value());
            let depth = surface - mix(|t| t.bed.value());
            if best.is_some_and(|(o, _, _)| o <= off) {
                continue;
            }
            let Some(speed) = self.speed_across(width, depth, off) else { continue };
            let along = DVec3::new(ex, 0.0, ez) / kn_math::det::sqrt(length2);
            best = Some((off, surface, along * speed));
        }
        best.map(|(_, surface, velocity)| (surface, velocity))
    }

    /// The surface speed `off` the centre line where the channel is `width` wide and the water `depth` deep, or none
    /// where the river does not reach.
    fn speed_across(&self, width: f64, depth: f64, off: f64) -> Option<f64> {
        if off <= 0.5 * width {
            return Some(self.main_speed(width, depth) * across(off, width));
        }
        let plain = self.plain?;
        let deep = depth - plain.banks.value() - plain.rise * (off - 0.5 * width);
        (deep > 0.0).then(|| law(deep, plain.roughness, self.slope))
    }
}
