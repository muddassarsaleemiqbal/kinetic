//! Which bench, and how wet its own ground is.

use kn_math::DVec3;
use kn_terrain_soil::Ledger;

use super::super::{Site, TerrainKind};
use super::tester::Dials;
use super::{
    banks, blades, dammed, gate, hillside, lifts, loading, navvy, paved, plates, rain, shovel, slopes, stony, tester,
    tipped,
};
use crate::machines::{digger, loader};
use crate::traction::dozer;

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

/// What a person works on a bench by hand.
#[derive(Clone)]
pub enum Hold {
    /// The cabs of its diggers or its dozers.
    Cabs(Cabs),
    /// The dials of its wheel testers.
    Dials(Dials),
}

/// One of the lab's benches: the six of `terrain.md` §9.2, the running water's (`air-water-hydro.md` §2.4) the
/// boulders' (`terrain.md` §3.9), a hillside's (§3.10) and the hand shovel's and the tipped
/// buckets' (§4.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Bench {
    /// Bench 1: a plate on each of the eight soils, loaded, unloaded and reloaded, its sinkage beside Bekker's.
    Plates,
    /// Bench 2: a driven tyre and a crawler's tracks tested over sand, loam, heavy-clay mud, peat and snow.
    Wheels,
    /// Bench 3: a crawler excavator digging T1's trench through loam, clay and sand to bedrock on its own engine and oil,
    /// its operator's levers or a person's opening its valves.
    Trench,
    /// Bench 4: a dozer on its own engine and oil pushing T3's heap, a tractor ploughing, a dozer ripping and a power harrow, side by side.
    Blades,
    /// Bench 5: a narrow outrigger and a wide mat under one load on soft clay, and cut faces in sand and clay.
    Slopes,
    /// Bench 6: one of the monster scenes T1–T6, at a scale.
    Monster(TerrainKind, u32),
    /// Bench 7: a cloudburst on heaps of sand, loam and clay beside their pits, a ditch let out on each.
    Rain,
    /// Bench 8: T1's excavator, on ideal drives, in ground whose clay is full of boulders; and beside it one digger with a hydraulic breaker and one with a grapple at big ones.
    Stony,
    /// Bench 9: a hand shovel digging a trench in loam.
    Shovel,
    /// Bench 10: buckets of sand, loam, sticky clay and slurry tipped side by side.
    Tipped,
    /// Bench 11: two pieces of a hillside over a road in days of rain, one felled and one wooded.
    Hillside,
    /// Bench 12: two rollers on loose lifts side by side, one shaking its drum and one not.
    Lifts,
    /// Bench 13: a hillside that slides across a stream and dams it.
    Dammed,
    /// Bench 14: two clay banks over a road in days of rain, one with a berm of gravel on its foot.
    Banks,
    /// Bench 16: a field's gate, the mud that tractors bring through it onto a road, and pickups that brake on that.
    Gate,
    /// Bench 15: a wheel loader taking a stockpile of gravel to a heap beside, by its driver or in a person's hands.
    Loading,
    /// Bench 17: that loader filling an articulated hauler over its side, which takes each load round, tips it and comes back.
    Quarry,
    /// Bench 20: a wheel loader back and forth over a concrete yard that lies flush in rolled gravel.
    Crossed,
    /// Bench 18: a concrete yard that a digger's breaker takes apart, and its plates carried off by a grapple.
    Paved,
    /// Bench 19: somebody on a plank digging a hole in loam with a long-handled shovel.
    Navvy,
}

/// The cabs of a bench's machines whose levers a person can take.
#[derive(Clone)]
pub enum Cabs {
    /// Crawler excavators'.
    Diggers(digger::Cabs),
    /// Bulldozers'.
    Dozers(dozer::Cabs),
    /// Wheel loaders'.
    Loaders(loader::Cabs),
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
            11 => Some(Self::Hillside),
            12 => Some(Self::Lifts),
            13 => Some(Self::Dammed),
            14 => Some(Self::Banks),
            15 => Some(Self::Loading),
            16 => Some(Self::Gate),
            17 => Some(Self::Quarry),
            18 => Some(Self::Paved),
            19 => Some(Self::Navvy),
            20 => Some(Self::Crossed),
            _ => None,
        }
    }

    /// Its title.
    #[must_use]
    pub fn title(self) -> String {
        match self {
            Self::Plates => "1  Plates on the eight soils".to_owned(),
            Self::Wheels => "2  A test tyre and tracks on sand, loam, mud, peat and snow".to_owned(),
            Self::Trench => "3  Excavator trench and spoil heap".to_owned(),
            Self::Blades => "4  Dozer, plough, ripper and power harrow".to_owned(),
            Self::Slopes => "5  Outrigger and mat; sand and clay faces".to_owned(),
            Self::Monster(kind, k) => format!("6  {} at x{k}", kind.name()),
            Self::Rain => "7  Rain on heaps of sand, loam and clay".to_owned(),
            Self::Stony => "8  Trench through stones and roots, a breaker, a grapple and a tree pulled over".to_owned(),
            Self::Shovel => "9  A hand shovel in loam".to_owned(),
            Self::Tipped => "0  Four soils tipped from a bucket".to_owned(),
            Self::Hillside => "-  A felled hillside and a wooded one in the rain".to_owned(),
            Self::Lifts => "=  A shaking roller and a still one on loose lifts".to_owned(),
            Self::Dammed => "<-  A hillside that dams a stream".to_owned(),
            Self::Loading => ";  A wheel loader and its stockpile".to_owned(),
            Self::Paved => "88  A concrete yard broken up".to_owned(),
            Self::Crossed => ";;;  A wheel loader over a concrete yard".to_owned(),
            Self::Navvy => "99  Somebody digging with a shovel".to_owned(),
            Self::Quarry => ";;  A wheel loader fills a hauler".to_owned(),
            Self::Banks => "\\  A bare clay bank and one with a berm".to_owned(),
            Self::Gate => "'  Mud from a field's gate on a road".to_owned(),
        }
    }

    /// Whether [`Self::build`] wets its ground as asked: benches 1, 2, 5, 7, 11, 13 and 14 build their own ground at that wetness;
    /// benches 3, 4, 8 to 10, 12 and 15 to 20 and the monster scenes build theirs as their scenes set it, and take no wetness.
    #[must_use]
    pub const fn wets(self) -> bool {
        match self {
            Self::Plates | Self::Wheels | Self::Slopes | Self::Rain | Self::Hillside | Self::Dammed | Self::Banks => {
                true
            }
            Self::Trench
            | Self::Blades
            | Self::Monster(..)
            | Self::Stony
            | Self::Shovel
            | Self::Tipped
            | Self::Lifts
            | Self::Loading
            | Self::Quarry
            | Self::Paved
            | Self::Crossed
            | Self::Navvy
            | Self::Gate => false,
        }
    }

    /// Where it is best seen from, what is looked at, m, and how much ground is drawn round that, m across, where that is neither its machines nor the middle of its ground.
    #[must_use]
    pub const fn looks(self) -> Option<([DVec3; 2], f64)> {
        match self {
            Self::Dammed => Some(dammed::LOOKS),
            Self::Banks => Some(banks::LOOKS),
            Self::Gate => Some(gate::LOOKS),
            Self::Loading => Some(loading::LOOKS),
            Self::Quarry => Some(loading::QUARRY),
            Self::Paved => Some(paved::LOOKS),
            Self::Shovel => Some(shovel::LOOKS),
            Self::Navvy => Some(navvy::LOOKS),
            Self::Crossed => Some(paved::OVER),
            _ => None,
        }
    }

    /// Its site as [`Self::build`] has it, and what a person can work on it by hand: the levers of bench 3's digger, of benches 8's and 18's
    /// with the breaker and the grapple, of the monster scene's and of bench 4's dozer, bench 15's, 17's and 20's loader, and the dials of bench 2's testers.
    #[must_use]
    pub fn open(self, wet: Wetness) -> (Site, Option<Hold>) {
        let k = match self {
            Self::Wheels => {
                let (site, dials) = tester::bench(wet);
                return (site, Some(Hold::Dials(dials)));
            }
            Self::Stony => {
                let (site, cabs) = stony::bench();
                return (site, cabs.map(|c| Hold::Cabs(Cabs::Diggers(c))));
            }
            Self::Paved => {
                let (site, cabs) = paved::bench().map_or_else(stony::bench, |(s, c)| (s, Some(c)));
                return (site, cabs.map(|c| Hold::Cabs(Cabs::Diggers(c))));
            }
            Self::Blades => {
                let (site, cabs) = blades::bench();
                return (site, Some(Hold::Cabs(Cabs::Dozers(cabs))));
            }
            Self::Loading => {
                let (site, cabs) = loading::bench();
                return (site, Some(Hold::Cabs(Cabs::Loaders(cabs))));
            }
            Self::Quarry => {
                let (site, cabs) = loading::quarry(Ledger::new()).unwrap_or_else(loading::bench);
                return (site, Some(Hold::Cabs(Cabs::Loaders(cabs))));
            }
            Self::Crossed => {
                let (site, cabs) = paved::crossed().unwrap_or_else(loading::bench);
                return (site, Some(Hold::Cabs(Cabs::Loaders(cabs))));
            }
            Self::Trench => 1,
            Self::Monster(TerrainKind::Digger, k) => k,
            _ => return (self.build(wet), None),
        };
        let diggers = digger::Scene::new(k).map(|s| (s.site, Some(Hold::Cabs(Cabs::Diggers(s.cabs)))));
        diggers.unwrap_or_else(|| (self.build(wet), None))
    }

    /// Its site, its own ground as wet as `wet` where it has its own.
    #[must_use]
    pub fn build(self, wet: Wetness) -> Site {
        match self {
            Self::Plates => plates::bench(wet),
            Self::Wheels => tester::bench(wet).0,
            Self::Trench => digger::scene(1),
            Self::Blades => blades::bench().0,
            Self::Slopes => slopes::bench(wet),
            Self::Monster(kind, k) => kind.build(k),
            Self::Rain => rain::bench(wet),
            Self::Stony => stony::bench().0,
            Self::Shovel => shovel::bench(),
            Self::Tipped => tipped::bench(),
            Self::Hillside => hillside::bench(wet),
            Self::Lifts => lifts::bench(),
            Self::Dammed => dammed::bench(wet),
            Self::Banks => banks::bench(wet),
            Self::Gate => gate::bench(),
            Self::Loading => loading::bench().0,
            Self::Quarry => loading::quarry(Ledger::new()).unwrap_or_else(loading::bench).0,
            Self::Paved => paved::bench().map_or_else(|| stony::bench().0, |b| b.0),
            Self::Crossed => paved::crossed().unwrap_or_else(loading::bench).0,
            Self::Navvy => navvy::bench(),
        }
    }
}
