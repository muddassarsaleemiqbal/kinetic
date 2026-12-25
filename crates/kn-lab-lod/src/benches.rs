//! The lab's benches, and the keys that show each, for the flicker test (`just flicker`).

use kn_shell::Bench;
use kn_stress::lod::monster::RoadTrain;
use kn_stress::lod::{Everything, FarAndBack, GridTown, LivingTown, LodBudget, LodKind, Tiers, TownSize, Yard};
use kn_stress::save::agreement;

/// Bench 2's town: 200 buses.
const SMALL: TownSize = TownSize { stations: 1, feeders: 4 };
/// The seed of what is drawn at random: the loads, the packs' charge and the storm.
const SEED: u64 = 1;

/// A bench's scene.
pub(crate) enum Shown {
    /// A town.
    Town(Box<GridTown>),
    /// The road train and its visitor.
    Train(Box<RoadTrain>),
    /// The site of fifty machines.
    Site(Box<Yard>),
    /// A car that is simplified and made whole again, and its twin that is not.
    Cars(Box<FarAndBack>),
    /// A town of cars.
    Living(Box<LivingTown>),
    /// All of it at once.
    Everything(Box<Everything>),
}

/// What the lab shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum LodBench {
    /// Bench 1: a car the player flies away from and back to, beside one they never leave.
    Twin,
    /// Bench 2: a small town to bring lines down in.
    Kron,
    /// Bench 3: L2 at a scale.
    Train(u32),
    /// Bench 4: L3 at a scale.
    Site(u32),
    /// Bench 5: L4, L1 and L5 at a scale.
    Town(u32),
    /// See `Town`.
    Living(u32),
    /// See `Town`.
    Everything(u32),
}

impl LodBench {
    /// The largest scale benches 3 to 5 are built at.
    pub(crate) const LARGEST: u32 = 8;

    /// Its number, the key it is on.
    pub(crate) const fn number(self) -> u32 {
        match self {
            Self::Twin => 1,
            Self::Kron => 2,
            Self::Train(_) => 3,
            Self::Site(_) => 4,
            Self::Town(_) => 5,
            Self::Living(_) => 6,
            Self::Everything(_) => 7,
        }
    }

    /// Its name on the panel.
    pub(crate) fn name(self) -> String {
        match self {
            Self::Twin => "a car 3 km away and back, against its twin".to_owned(),
            Self::Kron => "a 200-bus town reduced and woken".to_owned(),
            Self::Train(k) => format!("L2, the 100,080-part road train, ×{k}"),
            Self::Site(k) => format!("L3, fifty working machines, ×{k}"),
            Self::Town(k) => format!("L4, the 5,000-bus town, ×{k}"),
            Self::Living(k) => format!("L1, a town of 1,000 cars, ×{k}"),
            Self::Everything(k) => format!("L5, everything at once, ×{k}"),
        }
    }

    /// Its scale, and the same bench at another.
    pub(crate) const fn scale(self) -> Option<u32> {
        match self {
            Self::Twin | Self::Kron => None,
            Self::Train(k) | Self::Site(k) | Self::Town(k) | Self::Living(k) | Self::Everything(k) => Some(k),
        }
    }

    /// See `scale`.
    pub(crate) const fn at(self, k: u32) -> Self {
        match self {
            Self::Twin | Self::Kron => self,
            Self::Train(_) => Self::Train(k),
            Self::Site(_) => Self::Site(k),
            Self::Town(_) => Self::Town(k),
            Self::Living(_) => Self::Living(k),
            Self::Everything(_) => Self::Everything(k),
        }
    }

    /// Its scene's budget, and what it allows a frame on average at this scale, ms.
    pub(crate) const fn budget(self) -> (LodBudget, f64) {
        let budget = match self {
            Self::Twin | Self::Living(_) => LodKind::Living.budget(),
            Self::Everything(_) => LodKind::Everything.budget(),
            Self::Kron | Self::Town(_) => LodKind::Grid.budget(),
            Self::Train(_) => LodKind::Monster.budget(),
            Self::Site(_) => LodKind::Site.budget(),
        };
        let [twice, four, eight] = budget.scaled;
        let allowed = match self.scale() {
            None | Some(0 | 1) => budget.total.0,
            Some(2) => twice,
            Some(3 | 4) => four,
            Some(_) => eight,
        };
        (budget, allowed)
    }

    /// Its town, for a bench that has one.
    fn town(self) -> Option<GridTown> {
        match self {
            Self::Kron => GridTown::sized(SMALL, SEED, Tiers::Reduced),
            Self::Twin | Self::Train(_) | Self::Site(_) | Self::Living(_) | Self::Everything(_) => None,
            Self::Town(k) => GridTown::new(k, SEED, Tiers::Reduced),
        }
    }

    /// Builds it. `None` where a part of it cannot be built.
    pub(crate) fn build(self) -> Option<Shown> {
        match self {
            Self::Living(k) => LivingTown::whole(k).map(|t| Shown::Living(Box::new(t))),
            Self::Everything(k) => Everything::whole(k).map(|t| Shown::Everything(Box::new(t))),
            Self::Twin => FarAndBack::new().map(|t| Shown::Cars(Box::new(t))),
            Self::Train(k) => RoadTrain::whole(k).map(|t| Shown::Train(Box::new(t))),
            Self::Site(k) => Yard::whole(k).map(|y| Shown::Site(Box::new(y))),
            Self::Kron | Self::Town(_) => self.town().map(|t| Shown::Town(Box::new(t))),
        }
    }

    /// Its hash after `frames` frames, built afresh, on one thread and on ten.
    pub(crate) fn hashes(self, frames: u32) -> [Option<u64>; 2] {
        match self {
            Self::Living(k) => agreement(|| LivingTown::whole(k), frames),
            Self::Everything(k) => agreement(|| Everything::whole(k), frames),
            Self::Twin => agreement(FarAndBack::new, frames),
            Self::Train(k) => agreement(|| RoadTrain::whole(k), frames),
            Self::Site(k) => agreement(|| Yard::whole(k), frames),
            Self::Kron | Self::Town(_) => agreement(|| self.town(), frames),
        }
    }
}

/// Every bench.
#[must_use]
pub fn benches() -> Vec<Bench> {
    [
        ("1-Twin", "Digit1"),
        ("2-Kron", "Digit2"),
        ("3-L2", "Digit3"),
        ("4-L3", "Digit4"),
        ("5-L4", "Digit5"),
        ("6-L1", "Digit6"),
        ("7-L5", "Digit7"),
    ]
    .map(|(name, key)| Bench::new(name.to_owned(), &[key]))
    .to_vec()
}
