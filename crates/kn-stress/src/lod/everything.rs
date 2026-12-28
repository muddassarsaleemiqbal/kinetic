//! L5, everything at once (`lod.md` §5.1; plan 1.41): L1's town of a thousand cars with ten thousand on the roads
//! beyond it, L2's 100,080-part road train coming through its middle, twenty of L3's machines at work beside its road, L4's
//! 5,000-bus grid under it with its thunderstorm, and two cars a second made off the simulation's threads, set down, and taken away again ten seconds
//! later ([`stream`]).
//!
//! - **One player:** L2's, who flies in from 4 km at 40 m/s down the train's road, half way between two of the town's
//!   carriageways, boards it, breaks it, and flies off again. The town's cars and the grid's streets are as near as
//!   they are to that player, wherever the train has come to.
//! - **One budget:** the worst frame's 48,000 work units. The train the player boards is served first, as a pinned
//!   thing is, then the cars of the stream, then the site's machines, and the town's manager spends what is left. The grid's
//!   cost is not priced: it is one of the fixed loads.

mod stream;
#[cfg(test)]
mod tests;

use std::time::Instant;

use kn_lod_core::{WORST_FRAME_WU, WorkUnits};
use kn_math::DVec3;

use self::stream::Stream;
use super::bench::Scene;
use super::living::{EYE, LivingSize, LivingTown, Player};
use super::monster::{Phase, Plan, RoadTrain, START, Size, TrainReading};
use super::tiers::Tiers;
use super::town::{GridTown, TownSize};
use super::yard::{Yard, YardSize};
use crate::Hasher;
use crate::save::{Whole, part};

/// The train's road's line north of the town's middle, m: half way between two carriageways 800 m apart.
const NORTH: f64 = 400.0;
/// Where the site's own corner is, east and north of the town's middle, m: beside the train's road, where the player boards.
const SITE: (f64, f64) = (-250.0, 460.0);
/// The storm's seed.
const STORM: u64 = 5;

/// Its size.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EverythingSize {
    /// The living town's.
    pub town: LivingSize,
    /// The road train's, how many of them, and the player's visits.
    pub train: (u32, Size, Plan),
    /// The construction site's.
    pub site: YardSize,
    /// The grid's.
    pub grid: TownSize,
    /// Where the train's cab starts, east of the town's middle, m.
    pub west: f64,
    /// How many cars come each half second, and the ticks each stays.
    pub stream: (usize, u64),
}

/// What there is to see of it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EverythingReading {
    /// The road train and its player.
    pub train: TrainReading,
    /// Where the player is, east and north, m.
    pub player: (f64, f64),
    /// The work units held by the train, by the stream, by the site and by the town, and what they had between them.
    pub work: [u64; 5],
    /// How many of the site's machines are held at each tier, finest first.
    pub site: [usize; 5],
    /// Cars the stream has set down, and taken away.
    pub stream: (u64, u64),
}

/// The scene.
pub struct Everything {
    train: RoadTrain,
    town: LivingTown,
    site: Yard,
    grid: GridTown,
    stream: Stream,
    budget: WorkUnits,
    west: f64,
    steps: u64,
    /// Where the player was a frame ago.
    was: Option<(f64, f64)>,
    times: (f64, f64),
}

impl Everything {
    /// L5 at scale `k`: L1, L2 and L4 at `k`, `20 k` of L3's machines, and `k` cars each half second. `None` if a part cannot be built.
    #[must_use]
    pub fn whole(k: u32) -> Option<Self> {
        let n = usize::try_from(k.max(1)).ok()?;
        Self::sized(&EverythingSize {
            town: LivingSize { streets: n, each: 200, beyond: 10_000 * n },
            train: (k, Size::WHOLE, Plan { from: 4_000.0, stay: 10.0 }),
            site: YardSize {
                cranes: 4 * k,
                excavators: 4 * k,
                dozers: 2 * k,
                loaders: 2 * k,
                haulers: 6 * k,
                sets: 2 * k,
            },
            grid: TownSize { stations: 4 * n, feeders: 25 },
            west: -1_500.0,
            stream: (n, 2_400),
        })
    }

    /// The scene of `size`.
    #[must_use]
    pub fn sized(size: &EverythingSize) -> Option<Self> {
        let (trains, train, plan) = size.train;
        let town = LivingTown::sized(size.town, 2)?;
        let stream = Stream::new(town.standing(), size.stream);
        Some(Self {
            train: RoadTrain::new(trains, train, plan)?,
            site: Yard::new(size.site)?,
            grid: GridTown::sized(size.grid, STORM, Tiers::Reduced)?,
            stream,
            town,
            budget: WorkUnits(WORST_FRAME_WU.0 * u64::from(trains.max(1))),
            west: size.west,
            steps: 0,
            was: None,
            times: (0.0, 0.0),
        })
    }

    /// Where the player is, east and north, m.
    fn player(&self) -> (f64, f64) {
        let (east, north) = self.cab();
        (east + self.train.reading().gap, north)
    }

    /// The player led on to where the train's frame has brought them, and the budget shared out.
    fn lead(&mut self) {
        let at = self.player();
        let was = self.was.replace(at).unwrap_or(at);
        let velocity = (60.0 * (at.0 - was.0), 0.0);
        // Flying in they look west, down the road at the train; leaving, east.
        let way = if self.train.reading().phase == Phase::Leaving { 1.0 } else { -1.0 };
        let left = self.budget - self.train.cost() - self.stream.cost();
        self.site.lead(DVec3::new(at.0 - SITE.0, EYE, at.1 - SITE.1), left);
        let left = left - self.site.cost();
        self.town.lead(Player { place: at, way: (way, 0.0), velocity, eye: EYE }, left);
        self.grid.stand(Some(at));
    }

    /// Where the train's cab is, east and north, m.
    #[must_use]
    pub fn cab(&self) -> (f64, f64) {
        (self.west + self.train.reading().at - START, NORTH)
    }

    /// What there is to see of it.
    #[must_use]
    pub fn reading(&self) -> EverythingReading {
        let work =
            [self.train.cost().0, self.stream.cost().0, self.site.cost().0, self.town.reading().cost, self.budget.0];
        let site = self.site.reading().held;
        EverythingReading {
            site,
            train: self.train.reading(),
            player: self.player(),
            work,
            stream: self.stream.tally(),
        }
    }

    /// Its town.
    #[must_use]
    pub const fn town(&self) -> &LivingTown {
        &self.town
    }
}

impl Scene for Everything {
    /// One 240 Hz step; the train goes a frame at a time, on the first of four.
    fn step(&mut self) {
        let start = Instant::now();
        let mut lod = 0.0;
        if self.steps.is_multiple_of(4) {
            self.train.wait();
            self.train.frame();
            lod += self.train.times().lod;
            self.lead();
        }
        let now = self.steps;
        let (town, site, grid, stream) = (&mut self.town, &mut self.site, &mut self.grid, &mut self.stream);
        kn_physics::wide(|| {
            let rest = || rayon::join(|| grid.step(), || stream.step(now));
            rayon::join(|| town.step(), || rayon::join(|| site.step(), rest))
        });
        lod += self.town.reading().lod + self.grid.reading().lod + self.site.reading().lod * 1e-3;
        self.steps += 1;
        self.times = (lod, start.elapsed().as_secs_f64());
    }

    fn times(&mut self) -> (f64, f64) {
        self.times
    }

    fn woken(&mut self) -> u32 {
        Scene::woken(&mut self.town) + self.grid.reading().woken + self.train.reading().changes.0
    }

    fn faults(&self) -> Vec<(&'static str, u64)> {
        let (failed, unsettled) = self.train.faults();
        let mut out = Scene::faults(&self.town);
        out.extend(Scene::faults(&self.grid));
        let (faults, site_failed, site_unsettled) = self.site.faults();
        out.extend([
            ("the site's physics faults", faults),
            ("the site's failed solves", site_failed.into()),
            ("the site's unsettled solves", site_unsettled.into()),
            ("the train's failed solves", failed.into()),
            ("the train's unsettled solves", unsettled.into()),
            ("the train's builds and states lost", u64::from(self.train.wrong().is_some())),
            ("cars of the stream that failed", self.stream.failed()),
        ]);
        out
    }

    fn notes(&mut self) -> Vec<(&'static str, String)> {
        let r = self.reading();
        let mut out = vec![
            ("the train's tier, the player's distance", format!("LOD{}, {:.0} m", r.train.tier, r.train.gap)),
            ("the site's machines at LOD0 to LOD4", format!("{:?}", r.site)),
            ("work units, train, stream, site, town and all", r.work.map(|w| w.to_string()).join(", ")),
            ("cars set down and taken away", format!("{}, {}", r.stream.0, r.stream.1)),
        ];
        out.extend(Scene::notes(&mut self.town));
        out.extend(Scene::notes(&mut self.grid));
        out
    }
}

/// A save: the train's, the town's, the site's, the grid's and the stream's, the step, and where the player was.
type Kept = ([Vec<u8>; 5], u64, Option<(f64, f64)>);

impl Whole for Everything {
    fn frame(&mut self) {
        for _ in 0..4 {
            self.step();
        }
    }

    fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        for part in [self.train.hash(), self.town.hash(), self.site.hash(), self.grid.hash()] {
            h.u64(part);
        }
        self.stream.mix(&mut h);
        h.finish()
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        let site = Whole::save(&self.site)?;
        let parts = [self.train.save()?, self.town.save()?, site, self.grid.save()?, self.stream.save()?];
        part::write(&(parts, self.steps, self.was), "everything at once")
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let kept: Kept = part::read(bytes, "everything at once")?;
        let ([train, town, site, grid, stream], steps, was) = kept;
        self.train.load(&train)?;
        self.town.load(&town)?;
        Whole::load(&mut self.site, &site)?;
        self.grid.load(&grid)?;
        self.stream.load(&stream)?;
        (self.steps, self.was) = (steps, was);
        Ok(())
    }
}
