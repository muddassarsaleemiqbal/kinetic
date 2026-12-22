//! Which bench, and how wet its own ground is.

use super::super::{Site, TerrainKind};
use super::{blades, plates, rain, shovel, slopes, stony, strips, tipped};
use crate::machines::digger::{self, Cabs};

/// How wet a bench's own ground is (`terrain.md` §9.2, the lab's `M` key): its saturation before weather.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Wetness {
    /// Saturation 0.25.
    Dry,
    /// Saturation 0.6.
    #[default]
    Moist,
    /// Saturation 0.95.
    Saturated,
}

impl Wetness {
    /// The next, round from saturated to dry.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Dry => Self::Moist,
            Self::Moist => Self::Saturated,
            Self::Saturated => Self::Dry,
        }
    }

    /// The ground's moisture byte, saturation × 255.
    #[must_use]
    pub const fn byte(self) -> u8 {
        match self {
            Self::Dry => 64,
            Self::Moist => 153,
            Self::Saturated => 242,
        }
    }

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Dry => "dry",
            Self::Moist => "moist",
            Self::Saturated => "saturated",
        }
    }
}

/// One of the lab's benches: the six of `terrain.md` §9.2, the running water's (`air-water-hydro.md` §2.4) the
/// boulders' (`terrain.md` §3.9) and the hand shovel's and the tipped
/// buckets' (§4.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bench {
    /// Bench 1: a plate on each of the eight soils, loaded, unloaded and reloaded, its sinkage beside Bekker's.
    Plates,
    /// Bench 2: the test-wheel vehicle round a loop on each of sand, loam, heavy-clay mud, peat and snow.
    Wheels,
    /// Bench 3: a crawler excavator digging T1's trench through loam, clay and sand to bedrock on its own engine and oil,
    /// its operator's levers or a person's opening its valves.
    Trench,
    /// Bench 4: a dozer pushing T3's heap, a tractor ploughing and a dozer ripping, side by side.
    Blades,
    /// Bench 5: a narrow outrigger and a wide mat under one load on soft clay, and cut faces in sand and clay.
    Slopes,
    /// Bench 6: one of the monster scenes T1–T6, at a scale.
    Monster(TerrainKind, u32),
    /// Bench 7: a cloudburst on heaps of sand, loam and clay beside their pits, a ditch let out on each.
    Rain,
    /// Bench 8: T1's excavator, on ideal drives, in ground whose clay is full of boulders.
    Stony,
    /// Bench 9: a hand shovel digging a trench in loam.
    Shovel,
    /// Bench 10: buckets of sand, loam, sticky clay and slurry tipped side by side.
    Tipped,
}

impl Bench {
    /// The bench numbered `n` from 1, as its key; bench 6 opens on T1 at ×1.
    #[must_use]
    pub const fn numbered(n: u32) -> Option<Self> {
        match n {
            1 => Some(Self::Plates),
            2 => Some(Self::Wheels),
            3 => Some(Self::Trench),
            4 => Some(Self::Blades),
            5 => Some(Self::Slopes),
            6 => Some(Self::Monster(TerrainKind::Trench, 1)),
            7 => Some(Self::Rain),
            8 => Some(Self::Stony),
            9 => Some(Self::Shovel),
            10 => Some(Self::Tipped),
            _ => None,
        }
    }

    /// Its title.
    #[must_use]
    pub fn title(self) -> String {
        match self {
            Self::Plates => "1  Plates on the eight soils".to_owned(),
            Self::Wheels => "2  Test wheels on sand, loam, mud, peat and snow".to_owned(),
            Self::Trench => "3  Excavator trench and spoil heap".to_owned(),
            Self::Blades => "4  Dozer, plough and ripper".to_owned(),
            Self::Slopes => "5  Outrigger and mat; sand and clay faces".to_owned(),
            Self::Monster(kind, k) => format!("6  {} at x{k}", kind.name()),
            Self::Rain => "7  Rain on heaps of sand, loam and clay".to_owned(),
            Self::Stony => "8  Excavator trench through stony clay".to_owned(),
            Self::Shovel => "9  A hand shovel in loam".to_owned(),
            Self::Tipped => "0  Four soils tipped from a bucket".to_owned(),
        }
    }

    /// Whether [`Self::build`] wets its ground as asked: benches 1, 2, 5 and 7 build their own ground at that wetness;
    /// benches 3, 4 and 8 to 10 and the monster scenes build theirs as their scenes set it, and take no wetness.
    #[must_use]
    pub const fn wets(self) -> bool {
        match self {
            Self::Plates | Self::Wheels | Self::Slopes | Self::Rain => true,
            Self::Trench | Self::Blades | Self::Monster(..) | Self::Stony | Self::Shovel | Self::Tipped => false,
        }
    }

    /// Its site as [`Self::build`] has it, and the cabs of the diggers on it, whose levers a person can take: bench 3's, and
    /// the monster scene of them.
    #[must_use]
    pub fn open(self, wet: Wetness) -> (Site, Option<Cabs>) {
        let k = match self {
            Self::Trench => 1,
            Self::Monster(TerrainKind::Digger, k) => k,
            _ => return (self.build(wet), None),
        };
        digger::Scene::new(k).map_or_else(|| (self.build(wet), None), |s| (s.site, Some(s.cabs)))
    }

    /// Its site, its own ground as wet as `wet` where it has its own.
    #[must_use]
    pub fn build(self, wet: Wetness) -> Site {
        match self {
            Self::Plates => plates::bench(wet),
            Self::Wheels => strips::bench(wet),
            Self::Trench => digger::scene(1),
            Self::Blades => blades::bench(),
            Self::Slopes => slopes::bench(wet),
            Self::Monster(kind, k) => kind.build(k),
            Self::Rain => rain::bench(wet),
            Self::Stony => stony::bench(),
            Self::Shovel => shovel::bench(),
            Self::Tipped => tipped::bench(),
        }
    }
}
