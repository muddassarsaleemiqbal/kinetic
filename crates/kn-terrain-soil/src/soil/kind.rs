//! The eight deformable soil kinds and the four rigid surfaces (`terrain.md` §3.5).

use crate::soil::params::{CLAY, CRUSHED_ROCK, GRAVEL, LOAM, PEAT, SAND, SILT, SNOW, SoilParams};

/// A deformable soil: one of the eight kinds the mass ledger keeps (`terrain.md` §3.5). Mud is not a kind: it is the
/// wet state of clay, loam and silt ([`crate::wetted`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub enum SoilKind {
    /// Dry or damp sand.
    Sand,
    /// Sandy loam.
    Loam,
    /// Firm clay.
    Clay,
    /// Dense sandy gravel.
    Gravel,
    /// Muskeg and peat, unfrozen.
    Peat,
    /// Alluvial silt.
    Silt,
    /// Snow.
    Snow,
    /// Quarry or road aggregate.
    CrushedRock,
}

impl SoilKind {
    /// Every kind, in the ledger's order.
    pub const ALL: [Self; 8] =
        [Self::Sand, Self::Loam, Self::Clay, Self::Gravel, Self::Peat, Self::Silt, Self::Snow, Self::CrushedRock];

    /// Its place in the ledger, 0 to 7.
    #[must_use]
    pub const fn index(self) -> usize {
        match self {
            Self::Sand => 0,
            Self::Loam => 1,
            Self::Clay => 2,
            Self::Gravel => 3,
            Self::Peat => 4,
            Self::Silt => 5,
            Self::Snow => 6,
            Self::CrushedRock => 7,
        }
    }

    /// What a player calls it.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Sand => "sand",
            Self::Loam => "loam",
            Self::Clay => "clay",
            Self::Gravel => "gravel",
            Self::Peat => "peat",
            Self::Silt => "silt",
            Self::Snow => "snow",
            Self::CrushedRock => "crushed rock",
        }
    }

    /// Its parameters at its reference state.
    #[must_use]
    pub const fn params(self) -> &'static SoilParams {
        match self {
            Self::Sand => &SAND,
            Self::Loam => &LOAM,
            Self::Clay => &CLAY,
            Self::Gravel => &GRAVEL,
            Self::Peat => &PEAT,
            Self::Silt => &SILT,
            Self::Snow => &SNOW,
            Self::CrushedRock => &CRUSHED_ROCK,
        }
    }
}

/// A surface no tool digs: the rigid heightfield contact under the soil (`terrain.md` §3.1, finite-depth bedrock
/// floor), and paved slabs outside work sites.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub enum RigidSurface {
    /// Bedrock.
    Bedrock,
    /// Asphalt.
    Asphalt,
    /// Concrete.
    Concrete,
    /// Compacted aggregate (a finished road base).
    CompactedAggregate,
}
