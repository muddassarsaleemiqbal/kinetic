//! ISO 7451's struck and heaped capacity: the heap is a hip roof of 1:1 slopes over the strike-off plane.

use kn_units::{CubicMeters, Meters};

/// The volume of a 1:1 heap over a rectangular strike-off opening `width` by `length` (the shorter side first or
/// not: the shorter is taken as the width): a hip roof of height `s / 2`, `V = s² (3 l − s) / 12` with `s` the
/// shorter side and `l` the longer (ISO 7451:2007, *Earth-moving machinery — Volumetric ratings for hoe-type and
/// grab-type buckets of hydraulic excavators and backhoe loaders*, as `terrain.md` §4.2 A gives it).
#[must_use]
pub fn heap_volume(width: Meters, length: Meters) -> CubicMeters {
    let (s, l) = (width.value().min(length.value()), width.value().max(length.value()));
    if s.is_nan() || s <= 0.0 {
        return CubicMeters::new(0.0);
    }
    CubicMeters::new(s * s * (3.0 * l - s) / 12.0)
}

/// The heaped capacity: the struck volume and the 1:1 heap over its opening.
#[must_use]
pub fn heaped_volume(struck: CubicMeters, width: Meters, length: Meters) -> CubicMeters {
    CubicMeters::new(struck.value().max(0.0) + heap_volume(width, length).value())
}
