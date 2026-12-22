//! A screw behind its hull. The water there has been dragged along by the hull and comes to it slower than the hull goes, by the wake
//! fraction `w`; the screw draws it off the stern faster, whose lower pressure holds the hull back by the share `t` of its thrust.
//!
//! Holtrop and Mennen's regressions (J. Holtrop and G. G. J. Mennen, "An approximate power prediction method", *International
//! Shipbuilding Progress* 29 (335), 1982, and their 1978 paper for twin screws):
//!
//! - one screw at an open stern: `w = 0.3 C_B + 10 C_V C_B − 0.1`, `t = 0.10`;
//! - two or more: `w = 0.3095 C_B + 10 C_V C_B − 0.23 D/√(B T)`, `t = 0.325 C_B − 0.1885 D/√(B T)`,
//!
//! with `C_V = (1 + k) C_F + ΔC_F` the hull's viscous coefficient, so a foul hull drags more of the sea along. A
//! single screw in a full stern's own aperture sits in a heavier wake than this.
//!
//! Astern the screw is ahead of its hull, in water nothing has touched: no wake, and the same deduction.

use kn_math::det;
use kn_units::{Meters, MetersPerSecond};

use super::{Hull, Water, form_factor, friction_line};

/// The Froude number below which the hull's friction is read as at it: a hull hardly moving has no wake to speak of either way.
const SLOWEST: f64 = 0.1;

/// What a hull does to the screws behind it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Behind {
    /// The wake fraction `w`: the water meets the screw at `V (1 − w)`.
    pub wake: f64,
    /// The thrust deduction `t`: the hull is pushed by `T (1 − t)`.
    pub deduction: f64,
}

impl Behind {
    /// The water's speed into the screw with the hull making `way` through it.
    #[must_use]
    pub fn inflow(&self, way: MetersPerSecond) -> MetersPerSecond {
        if way.value() > 0.0 { way * (1.0 - self.wake) } else { way }
    }
}

/// What `hull` does at `speed` through `water` to its `screws` of `diameter`, its roughness allowance `roughness`.
#[must_use]
pub fn behind(
    hull: &Hull,
    water: &Water,
    speed: MetersPerSecond,
    (screws, diameter): (usize, Meters),
    roughness: f64,
) -> Behind {
    let (l, section) = (hull.length.value(), hull.beam.value() * hull.draft.value());
    if screws == 0 || l * section <= 0.0 {
        return Behind::default();
    }
    let block = det::clamp(hull.volume.value() / (l * section), 0.0, 1.0);
    let v = det::max(speed.value().abs(), SLOWEST * det::sqrt(water.gravity.value() * l));
    let reynolds = water.density.value() * v * l / water.viscosity.value();
    let viscous = form_factor(hull) * friction_line(reynolds) + roughness;
    let size = diameter.value() / det::sqrt(section);
    let (wake, deduction) = if screws == 1 {
        (0.3 * block + 10.0 * viscous * block - 0.1, 0.1)
    } else {
        (0.3095 * block + 10.0 * viscous * block - 0.23 * size, 0.325 * block - 0.1885 * size)
    };
    Behind { wake: det::clamp(wake, 0.0, 0.5), deduction: det::clamp(deduction, 0.0, 0.4) }
}
