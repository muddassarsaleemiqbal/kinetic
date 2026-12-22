//! The frozen turbulence field (§4; Mann 1998; Veers 1988): a periodic, divergence-free velocity field with the von
//! Kármán spectrum, built once per region from its seed and carried with the mean wind (Taylor's frozen-turbulence
//! hypothesis), so a 60 m boom and two vehicles side by side feel gusts that are right in space as well as in time.
//!
//! The spectrum is split in two at `|k| = π / 40` rad/m (80 m waves): a coarse box of 64 × 64 × 16 cells of 20 m
//! (1 280 m across, 320 m high) holds the large eddies, four cells to their shortest wave, and a fine box of
//! 64 × 64 × 32 cells of 2.5 m (160 m across, 80 m high) the small ones, twice its longest wave, so neither the box
//! size, the cell size nor a box's repeat sets the coherence up to 60 m apart. Each bin's amplitude is pre-divided by
//! the power that trilinear lookup keeps, `∏ (2 + cos kᵢΔ) / 3`, so the field as sampled carries the spectrum as
//! designed. The two boxes hold 4.7 MB a region.
//! The field has unit variance per component; [`turbulence`] scales it by §4.1's intensities at the query height.
//! Its integral scale is the region's choice.

mod grid;
mod spectrum;

use kn_math::DVec3;
use kn_units::{Meters, MetersPerSecond};

use super::Scales;
use grid::Grid;
pub use spectrum::{von_karman, von_karman_length};

/// The boxes: cells, cell size (m) and the wavenumbers each keeps, `[from, to)` rad/m.
const BOXES: [([usize; 3], f64, (f64, f64)); 2] = [
    ([64, 64, 16], 20.0, (0.0, core::f64::consts::PI / 40.0)),
    ([64, 64, 32], 2.5, (core::f64::consts::PI / 40.0, f64::INFINITY)),
];

/// A region's frozen turbulence: unit-variance velocity, periodic in all three directions.
#[derive(Clone, Debug, PartialEq)]
pub struct FrozenField {
    boxes: Vec<Grid>,
    scale: f64,
}

impl FrozenField {
    /// The field for `seed` with integral scale `scale` (the `L` of §4.1, not the von Kármán `L_vk = 1.339 L`).
    #[must_use]
    pub fn new(seed: u64, scale: Meters) -> Self {
        let l = kn_math::det::max(scale.value(), 1.0);
        let boxes =
            (0_u64..).zip(BOXES).map(|(i, (cells, step, keep))| Grid::new(seed, i, cells, step, l, keep)).collect();
        Self { boxes, scale: l }
    }

    /// The integral scale the field was built for.
    #[must_use]
    pub fn scale(&self) -> Meters {
        Meters::new(self.scale)
    }

    /// The unit-variance velocity at world point `p` (x, y up, z) in the field's own frame, world axes.
    #[must_use]
    pub fn sample(&self, p: DVec3) -> DVec3 {
        let DVec3 { x, y, z } = p;
        let mut sum = DVec3::ZERO;
        for b in &self.boxes {
            let [u, v, w] = b.sample([x, z, y]);
            sum += DVec3::new(u, w, v);
        }
        sum
    }
}

/// A field and how far the wind has carried it, m: the mean wind summed over the time it has blown, so a wind that veers or
/// drops bends the gusts' way and does not throw them across the map.
#[derive(Clone, Copy, Debug)]
pub struct Drifting<'a> {
    /// The field.
    pub field: &'a FrozenField,
    /// How far it has been carried, world axes.
    pub by: DVec3,
}

/// The turbulent velocity at world point `p` (x, y up, z): the field as `drifting` carries it, scaled by `scales`' intensities, along- and across-wind (equal under
/// MIL-F-8785C at every height) on the horizontal axes and vertical on y.
#[must_use]
pub fn turbulence(drifting: &Drifting<'_>, p: DVec3, scales: &Scales) -> DVec3 {
    let unit = drifting.field.sample(p - drifting.by);
    let [su, _, sw] = scales.sigma.map(MetersPerSecond::value);
    DVec3::new(unit.x * su, unit.y * sw, unit.z * su)
}

#[cfg(test)]
mod tests;
