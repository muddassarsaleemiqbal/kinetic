//! The damage-and-wear scenes and their budgets (`damage-wear.md` §5.1, §5.2): the damage and wear crates' own time a
//! 60 fps frame at ×1, its worst frame, and the scaling targets.

use super::collapse::dw1;
use super::cranes::dw3;
use super::crew::Scene;
use super::everything::dw6;
use super::fires::dw5;
use super::fleet::dw4;
use super::pileup::dw2;

/// A scene's damage-and-wear budget.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DamageBudget {
    /// The average allowed at ×1, ms.
    pub average: f64,
    /// The worst frame allowed at ×1, ms.
    pub worst: f64,
    /// The averages allowed at ×2, ×4 and ×8, ms.
    pub scaled: [f64; 3],
    /// The most `average(×8) / average(×1)` may be.
    pub ratio: f64,
}

/// The damage-and-wear scenes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum DamageKind {
    /// DW1: a 100,000-part structure collapsing.
    Collapse,
    /// DW2: a 100-vehicle pile-up.
    PileUp,
    /// DW3: cranes and excavators fatiguing over a simulated year.
    Fatigue,
    /// DW4: a hundred working vehicles wearing, leaking and faulting.
    Wear,
    /// DW5: fires under loaded steel, fought.
    Fire,
    /// DW6: everything at once.
    Everything,
}

impl DamageKind {
    /// Every scene, in the design's order.
    pub const ALL: [Self; 6] = [Self::Collapse, Self::PileUp, Self::Fatigue, Self::Wear, Self::Fire, Self::Everything];

    /// Its short name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Collapse => "DW1-collapse",
            Self::PileUp => "DW2-pileup",
            Self::Fatigue => "DW3-fatigue",
            Self::Wear => "DW4-wear",
            Self::Fire => "DW5-fire",
            Self::Everything => "DW6-everything",
        }
    }

    /// A scene by its short name or number (`dw5`, `fire`, `DW5-fire`).
    #[must_use]
    pub fn by_name(name: &str) -> Option<Self> {
        let lower = name.to_ascii_lowercase();
        Self::ALL.into_iter().find(|k| {
            let n = k.name().to_ascii_lowercase();
            n == lower || n.split('-').any(|part| part == lower)
        })
    }

    /// Its budget (§5.2).
    #[must_use]
    pub const fn budget(self) -> DamageBudget {
        let (average, worst, scaled, ratio) = match self {
            Self::Collapse => (3.5, 8.0, [7.2, 14.8, 30.5], 8.7),
            Self::PileUp => (2.8, 6.0, [5.8, 11.8, 24.5], 8.8),
            Self::Fatigue => (1.2, 2.2, [2.5, 5.1, 10.4], 8.7),
            Self::Wear => (0.8, 1.8, [1.7, 3.5, 7.2], 9.0),
            Self::Fire => (0.6, 1.5, [1.3, 2.7, 5.5], 9.2),
            Self::Everything => (3.8, 7.0, [7.8, 16.0, 33.0], 8.7),
        };
        DamageBudget { average, worst, scaled, ratio }
    }

    /// The scene at `scale`; `None` for one not built yet.
    #[must_use]
    pub fn scene(self, scale: u32) -> Option<Scene> {
        match self {
            Self::Collapse => Some(dw1(scale)),
            Self::PileUp => Some(dw2(scale)),
            Self::Fatigue => Some(dw3(scale)),
            Self::Wear => Some(dw4(scale)),
            Self::Fire => Some(dw5(scale)),
            Self::Everything => Some(dw6(scale)),
        }
    }
}
