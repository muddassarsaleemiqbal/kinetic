//! The lie of the land as the wind meets it (`air-water-atmosphere.md` §3.3, item 1): what `kn-atmo`'s [`Orography`] asks of the ground, read by heights along
//! the wind, 300 m up it and as far down.
//!
//! - **The slope** the wind climbs under the point, over 50 m either side.
//! - **A crest:** ground falling away upwind and none higher downwind. Its height `H` is over the lowest ground upwind within reach, its half-length `L` how far
//!   upwind it has fallen by half of `H`, and its hill `Φ = H / L`. Taylor and Lee's speedup is `2 Φ` for a ridge and `0.8 Φ` for a scarp that
//!   stays high ("Simple guidelines for estimating wind speed variations due to small-scale topographic features", *Climatological
//!   Bulletin* 18(2), 1984), so between the two it goes by how much of `H` is lost again downwind.
//! - **A lee:** the ground upwind that stands steepest over the point, where it rises over 0.15 (§3.3).

use kn_atmo::wind::Orography;
use kn_math::{DVec3, det};
use kn_terrain_world::{CellPos, World};
use kn_units::Meters;

/// How far up and down the wind the ground is read, m.
const PROBES: [f64; 7] = [10.0, 25.0, 50.0, 100.0, 150.0, 200.0, 300.0];
/// Over how far either side the slope is read, m.
const SLOPE: f64 = 50.0;
/// The least steep rise upwind that shelters (§3.3).
const STEEP: f64 = 0.15;
/// The share of a ridge's speedup a scarp gives, `0.8 / 2`.
const SCARP: f64 = 0.4;
/// The lowest crest that counts, m: a kerb or a heap of soil is the roughness's.
const LEAST: f64 = 3.0;

/// The ground under a point and its shape for the wind there.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Lie {
    /// Its height.
    pub ground: Meters,
    /// Its shape.
    pub shape: Orography,
}

impl Lie {
    /// Flat ground at `ground`.
    #[must_use]
    pub const fn flat(ground: Meters) -> Self {
        Self { ground, shape: Orography::FLAT }
    }

    /// The land whose height is `height(x, z)`, under `at` in a wind along `wind` (its level part).
    pub fn of(height: impl Fn(f64, f64) -> f64, at: DVec3, wind: DVec3) -> Self {
        let here = height(at.x, at.z);
        let speed = det::hypot(wind.x, wind.z);
        if speed <= 0.0 {
            return Self::flat(Meters::new(here));
        }
        let (east, south) = (wind.x / speed, wind.z / speed);
        let along = |s: f64| height(at.x + east * s, at.z + south * s);
        let (up, down) = (PROBES.map(|d| along(-d)), PROBES.map(along));
        let slope = (along(SLOPE) - along(-SLOPE)) / (2.0 * SLOPE);
        let (hill, half_length) = crest(here, &up, &down);
        // The rise that stands steepest over the point.
        let steep = |(d, h): (f64, f64)| ((h - here) / d, d, h - here);
        let (rise, distance) = PROBES
            .into_iter()
            .zip(up)
            .map(steep)
            .filter(|&(rises, ..)| rises > STEEP)
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map_or((0.0, 0.0), |(_, d, h)| (h, d));
        let shape = Orography {
            slope,
            hill,
            half_length: Meters::new(half_length),
            lee_rise: Meters::new(rise),
            lee_distance: Meters::new(distance),
        };
        Self { ground: Meters::new(here), shape }
    }
}

/// The hill `Φ` and half-length of the crest at a point `here` high with ground `up` and `down` the wind of it; none where it is no crest.
fn crest(here: f64, up: &[f64; 7], down: &[f64; 7]) -> (f64, f64) {
    let lowest = |side: &[f64; 7]| side.iter().copied().fold(here, f64::min);
    let height = here - lowest(up);
    // Ground still rising takes the crest from it: all of it by a tenth of its height.
    let higher = down.iter().chain(up).copied().fold(here, f64::max) - here;
    let share = 1.0 - higher / (0.1 * height.max(1e-9));
    if height < LEAST || share <= 0.0 {
        return (0.0, 0.0);
    }
    let half = here - 0.5 * height;
    let mut last = (0.0, here);
    for (d, h) in PROBES.into_iter().zip(*up) {
        if h <= half {
            let length = last.0 + (d - last.0) * (last.1 - half) / (last.1 - h).max(1e-9);
            let falls = ((here - lowest(down)) / height).clamp(0.0, 1.0);
            return (share * (SCARP + (1.0 - SCARP) * falls) * height / length.max(1.0), length);
        }
        last = (d, h);
    }
    (0.0, 0.0)
}

/// How the land of `world` lies under `at` in a wind along `wind`.
#[must_use]
pub fn lie(world: &World, at: DVec3, wind: DVec3) -> Lie {
    Lie::of(|x, z| world.surface(CellPos::under(Meters::new(x), Meters::new(z))), at, wind)
}

#[cfg(test)]
mod tests;
