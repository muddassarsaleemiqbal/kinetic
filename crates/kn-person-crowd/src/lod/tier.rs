//! Which level a person is simulated at, from their distance to the player.

/// A level of detail.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub enum Lod {
    /// LOD0: the fifteen-segment body (`kn-couple-person`), the player and the nearest few.
    Full,
    /// LOD1: one upright rigid body with the balance's wrench (`kn-couple-person`), 25–80 m.
    Reduced,
    /// LOD2: a point on the ground stepped by social forces at 30 Hz, 80–300 m.
    Kinematic,
    /// LOD3: a position on a daily route as a function of time, beyond 300 m.
    Statistical,
}

/// The distance bands, each crossed only past a ±5 m hysteresis so a person on a boundary never thrashes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LodPolicy {
    /// Up to here a person may be full, if among the [`LodPolicy::full_count`] nearest, m.
    pub full: f64,
    /// Up to here reduced, m.
    pub reduced: f64,
    /// Up to here kinematic; beyond, statistical, m.
    pub kinematic: f64,
    /// The hysteresis each side of a boundary, m.
    pub hysteresis: f64,
    /// How many people at most are full besides the player.
    pub full_count: usize,
}

impl LodPolicy {
    /// The design's bands: the nearest 6 within 25 m full, 25–80 m reduced, 80–300 m kinematic, beyond
    /// statistical, ±5 m of hysteresis (`person-body-balance.md` §5).
    pub const DESIGN: Self = Self { full: 25.0, reduced: 80.0, kinematic: 300.0, hysteresis: 5.0, full_count: 6 };

    /// The level by distance alone for someone now at `current` and `distance` m away: a boundary is crossed
    /// outward only past it plus the hysteresis and inward only inside it minus the hysteresis. Full is a level by
    /// count as well; this returns at most [`Lod::Reduced`] for someone not already full, and the caller picks the
    /// nearest few.
    #[must_use]
    pub fn by_distance(&self, current: Lod, distance: f64) -> Lod {
        let h = self.hysteresis;
        let bounds = [(Lod::Full, self.full), (Lod::Reduced, self.reduced), (Lod::Kinematic, self.kinematic)];
        // The deepest level whose outer boundary (shifted by the hysteresis towards the current level) is beyond
        // the distance.
        let mut level = Lod::Statistical;
        for (lod, edge) in bounds.iter().rev() {
            let shifted = if *lod >= current { edge + h } else { edge - h };
            if distance <= shifted {
                level = *lod;
            }
        }
        if level == Lod::Full && current != Lod::Full { Lod::Reduced } else { level }
    }
}
