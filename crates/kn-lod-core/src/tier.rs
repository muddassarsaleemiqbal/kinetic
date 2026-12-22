//! The five simulation tiers (`lod.md` §2).

/// How finely an entity is simulated, from full detail down to asleep. Ordered so that a larger tier is coarser.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub enum SimLod {
    /// LOD0, full: the whole tree at 240 Hz with its stress, contacts and networks.
    #[default]
    Full,
    /// LOD1, reduced: the same model at 60 Hz.
    Reduced,
    /// LOD2, lumped: a generic reduced tree at 30 Hz.
    Lumped,
    /// LOD3, statistical: no bodies or matrices, route dynamics at 10 Hz; only for an entity with a driver on its
    /// route.
    Statistical,
    /// LOD4, asleep: nothing stepped until it is woken.
    Asleep,
}

impl SimLod {
    /// Every tier, finest first.
    pub const ALL: [Self; 5] = [Self::Full, Self::Reduced, Self::Lumped, Self::Statistical, Self::Asleep];

    /// The tier's index, 0 for LOD0.
    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Self::Full => 0,
            Self::Reduced => 1,
            Self::Lumped => 2,
            Self::Statistical => 3,
            Self::Asleep => 4,
        }
    }

    /// The master 240 Hz ticks between its steps: 1, 4, 8 and 24 (240, 60, 30 and 10 Hz); none when asleep.
    #[must_use]
    pub const fn divisor(self) -> Option<u32> {
        match self {
            Self::Full => Some(1),
            Self::Reduced => Some(4),
            Self::Lumped => Some(8),
            Self::Statistical => Some(24),
            Self::Asleep => None,
        }
    }

    /// The next finer tier among the stepped ones, if any: LOD1 to LOD0, LOD2 to LOD1, LOD3 to LOD2. Asleep wakes to
    /// whatever the manager decides, so it has none.
    #[must_use]
    pub const fn finer(self) -> Option<Self> {
        match self {
            Self::Reduced => Some(Self::Full),
            Self::Lumped => Some(Self::Reduced),
            Self::Statistical => Some(Self::Lumped),
            Self::Full | Self::Asleep => None,
        }
    }

    /// The next coarser tier among the stepped ones, if any: LOD0 to LOD1, LOD1 to LOD2, LOD2 to LOD3.
    #[must_use]
    pub const fn coarser(self) -> Option<Self> {
        match self {
            Self::Full => Some(Self::Reduced),
            Self::Reduced => Some(Self::Lumped),
            Self::Lumped => Some(Self::Statistical),
            Self::Statistical | Self::Asleep => None,
        }
    }
}
