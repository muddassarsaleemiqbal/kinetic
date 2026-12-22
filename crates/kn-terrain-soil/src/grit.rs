//! How hard a soil is on steel (`damage-wear-wear-faults.md` §2.8).

use crate::SoilKind;

/// How much of a soil wears steel as quartz does, 0 to 1: the share of its grains harder than the steel and large
/// enough to plough it. Gravel's 0.9 and loam's 0.15 are the design's (WR-09); the rest stand between them by their
/// sand, and are estimates: no measured abrasiveness of these eight kinds is in hand.
#[must_use]
pub const fn grit(kind: SoilKind) -> f64 {
    match kind {
        SoilKind::Gravel | SoilKind::CrushedRock => 0.9,
        SoilKind::Sand => 0.7,
        SoilKind::Loam => 0.15,
        SoilKind::Silt => 0.08,
        SoilKind::Clay => 0.05,
        SoilKind::Peat => 0.01,
        SoilKind::Snow => 0.0,
    }
}
