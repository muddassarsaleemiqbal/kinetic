//! The air-and-water scenes and their budgets (`air-water.md` §5.1, §5.2): the air and water's own time a 60 fps
//! frame at ×1, its worst frame, and the scaling targets, the machines left out as the design's table does.

use super::airfield::aw5;
use super::coast::aw6;
use super::convoy::aw4;
use super::crew::Scene;
use super::fleet::aw1;
use super::rotorcraft::aw3;
use super::scene::AirWaterScene;
use super::ship::aw2;

/// A scene's air-and-water budget.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AirWaterBudget {
    /// The average allowed at ×1, ms.
    pub average: f64,
    /// The worst frame allowed at ×1, ms.
    pub worst: f64,
    /// The averages allowed at ×2, ×4 and ×8, ms.
    pub scaled: [f64; 3],
    /// The most `average(×8) / average(×1)` may be.
    pub ratio: f64,
}

/// The air-and-water scenes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum AirWaterKind {
    /// AW1: 100 boats in a Force 8 storm, 20 of them flooding.
    Boats,
    /// AW2: a 100,000-part ship, breached mid-run.
    Ship,
    /// AW3: 50 helicopters in a storm and in formation.
    Helicopters,
    /// AW4: 100 vehicles in crosswind, puddles and a river to wade.
    Vehicles,
    /// AW5: 20 aircraft and their wake turbulence.
    Aircraft,
    /// AW6: a storm coast, everything at once.
    Coast,
}

impl AirWaterKind {
    /// Every scene, in the design's order.
    pub const ALL: [Self; 6] =
        [Self::Boats, Self::Ship, Self::Helicopters, Self::Vehicles, Self::Aircraft, Self::Coast];

    /// Its short name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Boats => "AW1-boats",
            Self::Ship => "AW2-ship",
            Self::Helicopters => "AW3-helicopters",
            Self::Vehicles => "AW4-vehicles",
            Self::Aircraft => "AW5-aircraft",
            Self::Coast => "AW6-coast",
        }
    }

    /// A scene by its short name or number (`aw1`, `boats`, `AW1-boats`).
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
    pub const fn budget(self) -> AirWaterBudget {
        let (average, worst, scaled, ratio) = match self {
            Self::Boats => (3.5, 5.5, [7.2, 14.8, 30.0], 8.6),
            Self::Ship => (0.8, 2.5, [1.7, 3.5, 7.2], 9.0),
            Self::Helicopters => (2.5, 4.0, [5.2, 10.6, 21.8], 8.7),
            Self::Vehicles => (1.5, 2.5, [3.1, 6.4, 13.0], 8.7),
            Self::Aircraft => (1.2, 2.2, [2.5, 5.1, 10.5], 8.8),
            Self::Coast => (3.8, 6.0, [7.8, 16.0, 32.5], 8.6),
        };
        AirWaterBudget { average, worst, scaled, ratio }
    }

    /// The scene at `scale`, as the bench drives it.
    #[must_use]
    pub fn build(self, scale: u32) -> Option<Box<dyn AirWaterScene>> {
        Some(Box::new(self.scene(scale)))
    }

    /// The scene at `scale`, its world and sea open to look at.
    #[must_use]
    pub fn scene(self, scale: u32) -> Scene {
        match self {
            Self::Boats => aw1(scale),
            Self::Ship => aw2(scale),
            Self::Helicopters => aw3(scale),
            Self::Vehicles => aw4(scale),
            Self::Aircraft => aw5(scale),
            Self::Coast => aw6(scale),
        }
    }
}
