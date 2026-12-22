//! The terrain scenes and their budgets (`terrain.md` §7.1, §7.2).

use super::Site;

/// A terrain scene's terrain-only budget: per 60 fps frame at ×1, and the scaling targets (`terrain.md` §7.2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TerrainBudget {
    /// The average allowed at ×1, ms.
    pub average: f64,
    /// The worst frame allowed at ×1, ms.
    pub worst: f64,
    /// The averages allowed at ×2, ×4 and ×8, ms.
    pub scaled: [f64; 3],
    /// The most `average(×8) / average(×1)` may be: linear scaling.
    pub ratio: f64,
}

/// The terrain scenes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum TerrainKind {
    /// T1: an excavator digging a 100 m trench to bedrock through three layers and pouring a spoil heap beside it.
    Trench,
    /// T2: 100 vehicles driving without stop across a 200 × 200 m field of saturated mud.
    Mud,
    /// T3: a dozer pushing a 50 m³ heap 40 m across uneven ground, going round it and pushing it back.
    Dozer,
    /// T4: four tractors ploughing and two dozers ripping a 100 × 100 m field of compacted loam over clay.
    Tillage,
    /// T5: ten vehicles at 40 m/s crossing a 128 × 128 km world rutted in 200 regions, under a sweeping rain front.
    Streaming,
    /// T6: a construction site with every machine at once, under a passing band of rain.
    Everything,
    /// T1 again, dug by a real excavator: engine, pump, valves, rams and tracks (plan 1.19).
    Digger,
    /// T6 again, every machine on its own engine, hydraulics and driveline (plan 1.19).
    Engines,
}

impl TerrainKind {
    /// Every scene built so far, in the design's order.
    pub const ALL: [Self; 8] = [
        Self::Trench,
        Self::Mud,
        Self::Dozer,
        Self::Tillage,
        Self::Streaming,
        Self::Everything,
        Self::Digger,
        Self::Engines,
    ];

    /// Its short name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Trench => "T1-trench",
            Self::Mud => "T2-mud",
            Self::Dozer => "T3-dozer",
            Self::Tillage => "T4-tillage",
            Self::Streaming => "T5-streaming",
            Self::Everything => "T6-everything",
            Self::Digger => "T1-digger",
            Self::Engines => "T6-engines",
        }
    }

    /// A scene by its short name or its number (`t1`, `trench`, `T1-trench`).
    #[must_use]
    pub fn by_name(name: &str) -> Option<Self> {
        let lower = name.to_ascii_lowercase();
        Self::ALL.into_iter().find(|k| {
            let n = k.name().to_ascii_lowercase();
            n == lower || n.split('-').any(|part| part == lower)
        })
    }

    /// Its budget (`terrain.md` §7.2).
    #[must_use]
    pub const fn budget(self) -> TerrainBudget {
        match self {
            Self::Trench | Self::Digger => {
                TerrainBudget { average: 0.6, worst: 1.5, scaled: [1.2, 2.5, 5.5], ratio: 9.2 }
            }
            Self::Mud => TerrainBudget { average: 2.0, worst: 3.5, scaled: [4.2, 8.5, 17.5], ratio: 8.8 },
            Self::Dozer => TerrainBudget { average: 0.8, worst: 1.8, scaled: [1.6, 3.3, 7.0], ratio: 8.8 },
            Self::Tillage => TerrainBudget { average: 1.0, worst: 2.2, scaled: [2.1, 4.3, 9.0], ratio: 9.0 },
            Self::Streaming => TerrainBudget { average: 0.5, worst: 2.0, scaled: [1.0, 2.1, 4.5], ratio: 9.0 },
            Self::Everything | Self::Engines => {
                TerrainBudget { average: 3.0, worst: 5.0, scaled: [6.2, 12.8, 26.0], ratio: 8.7 }
            }
        }
    }

    /// The scene at `scale` (1, 2, 4 or 8 times).
    #[must_use]
    pub fn build(self, scale: u32) -> Site {
        match self {
            Self::Trench => super::trench::scene(scale),
            Self::Mud => super::mud::scene(scale),
            Self::Dozer => super::dozer::scene(scale),
            Self::Tillage => super::tillage::scene(scale),
            Self::Streaming => super::roads::scene(scale),
            Self::Everything => super::everything::scene(scale),
            Self::Digger => crate::machines::digger::scene(scale),
            Self::Engines => crate::machines::worksite::scene(scale),
        }
    }
}
