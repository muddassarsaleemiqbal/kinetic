//! The bands and their hysteresis.

use super::{Lod, LodPolicy};

const P: LodPolicy = LodPolicy::DESIGN;

/// Crossing 300 m: a kinematic person stays kinematic to 305 m; a statistical one comes in only inside 295 m.
#[test]
fn hysteresis_at_each_boundary() {
    assert_eq!(P.by_distance(Lod::Kinematic, 304.9), Lod::Kinematic);
    assert_eq!(P.by_distance(Lod::Kinematic, 305.1), Lod::Statistical);
    assert_eq!(P.by_distance(Lod::Statistical, 296.0), Lod::Statistical);
    assert_eq!(P.by_distance(Lod::Statistical, 294.9), Lod::Kinematic);
    assert_eq!(P.by_distance(Lod::Reduced, 84.9), Lod::Reduced);
    assert_eq!(P.by_distance(Lod::Reduced, 85.1), Lod::Kinematic);
    assert_eq!(P.by_distance(Lod::Kinematic, 75.1), Lod::Kinematic);
    assert_eq!(P.by_distance(Lod::Kinematic, 74.9), Lod::Reduced);
    // Full is by count: by distance alone a reduced person never becomes full, and a full one stays full to 30 m.
    assert_eq!(P.by_distance(Lod::Reduced, 1.0), Lod::Reduced);
    assert_eq!(P.by_distance(Lod::Full, 29.9), Lod::Full);
    assert_eq!(P.by_distance(Lod::Full, 30.1), Lod::Reduced);
    // A jump across several bands lands where it belongs.
    assert_eq!(P.by_distance(Lod::Statistical, 10.0), Lod::Reduced);
    assert_eq!(P.by_distance(Lod::Full, 1_000.0), Lod::Statistical);
}
