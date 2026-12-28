//! What every air-and-water scene is made of (`air-water.md` §5.1, §6.5): crews of craft that put their loads on one
//! shared world each step, under one sea and its wind. AW1–AW5 are one crew each; AW6, the storm coast, is all five
//! crews in the same world, so a boat can strike the ship and every body takes the same physics step.
//!
//! Each 240 Hz step, in §6.5's order: each 60 Hz frame the ocean's bands; then every crew's air and water loads (and
//! any edits it makes to its welds); then the one physics step.

use std::time::Instant;

use kn_atmo::Air;
use kn_math::{DVec3, det};
use kn_physics::{BodyId, Notebook, Notes, Settings, World};
use kn_units::{Meters, Seconds};
use kn_water_surface::{Ocean, OceanFrame, SeaState};
use rayon::prelude::*;

use super::boat::GRAVITY;
use super::fleet::{PER_FRAME, SEED, STEPS, storm};
use super::scene::{AirWaterScene, FleetSplit, Tally};
use super::seen::Seen;
use crate::hash::Hasher;
use crate::lod::Tiers;

/// The sea every crew on it shares: the ocean, its surface at the last 60 Hz frame, the peak waves' wavenumber and
/// the storm's wind over it.
pub struct Sea {
    pub(super) ocean: Ocean,
    pub(super) frame: OceanFrame,
    wavenumber: f64,
    wind: DVec3,
}

impl Sea {
    /// The Force 8 storm of §5.1 ([`storm`]).
    #[must_use]
    pub fn storm() -> Self {
        Self::of(&storm())
    }

    /// The deep sea in the state `sea`. Two states' seas are of the same waves, each as high as its state has it, so a sea
    /// followed from one state to the next ([`Scene::follow`]) goes on without a jump.
    #[must_use]
    pub fn of(sea: &SeaState) -> Self {
        let ocean = Ocean::new(SEED, sea, None);
        let frame = ocean.frame(Seconds::new(0.0));
        let peak = sea.peak().value();
        let (heading, speed) = (sea.heading.value(), sea.wind.value());
        let wind = DVec3::new(det::cos(heading), 0.0, det::sin(heading)) * speed;
        Self { ocean, frame, wavenumber: peak * peak / GRAVITY, wind }
    }

    /// Its ocean.
    #[must_use]
    pub const fn ocean(&self) -> &Ocean {
        &self.ocean
    }

    /// Its surface at the last 60 Hz frame.
    #[must_use]
    pub const fn frame(&self) -> &OceanFrame {
        &self.frame
    }

    /// The peak waves' wavenumber, rad/m.
    #[must_use]
    pub const fn wavenumber(&self) -> f64 {
        self.wavenumber
    }

    /// The storm's wind, world axes, m/s.
    #[must_use]
    pub const fn wind(&self) -> DVec3 {
        self.wind
    }

    /// Its significant wave height.
    #[must_use]
    pub fn significant_height(&self) -> Meters {
        self.ocean.significant_height()
    }
}

/// The step a crew loads for.
pub struct Step<'a> {
    /// Its number from the start.
    pub number: u64,
    /// Its time.
    pub now: Seconds,
    /// The sea, if the scene has one.
    pub sea: Option<&'a Sea>,
    /// The air over the scene, if a weather blows on it: each craft reads its own place's. Without one the crews keep
    /// the wind they were made in.
    pub air: Option<&'a Air<'a>>,
    /// Where the player is, for what may be simplified far from them ([`super::rounds`]); nowhere in a scene that is run whole.
    pub eye: Option<DVec3>,
}

/// Works out every craft's loads for the coming step side by side, each on a [`Notebook`] over `world` as it stands, and
/// puts them on it craft by craft, in their order: the same to the bit as one after another.
pub(super) fn side_by_side<C: IndexedParallelIterator>(
    world: &mut World,
    craft: C,
    load: impl Fn(&mut Notebook<'_>, C::Item) + Sync,
) {
    let before = &*world;
    let notes: Vec<Notes> = craft
        .with_max_len(1)
        .map(|craft| {
            let mut notes = Notebook::new(before);
            load(&mut notes, craft);
            notes.close()
        })
        .collect();
    world.take_all(notes);
}

/// The time at step `steps`.
pub(super) fn time(steps: u64) -> Seconds {
    Seconds::new(f64::from(u32::try_from(steps).unwrap_or(u32::MAX)) / f64::from(STEPS))
}

/// What a scene's craft did, summed over its crews.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Count {
    /// The sum of their speeds ahead, m/s.
    pub speed: f64,
    /// How many were counted.
    pub craft: f64,
    /// The water in their compartments, m³.
    pub flooded: f64,
    /// Those awash, down or stopped (each crew says which).
    pub awash: usize,
}

/// A crew of craft in a shared world.
pub trait Crew: Send + Sync {
    /// Puts its air and water loads (and any edits) on `world` for the coming step; returns their times. Its
    /// `physics` is any of its work that belongs with the physics (a truck's road), done before the world steps.
    fn load(&mut self, world: &mut World, step: &Step<'_>) -> FleetSplit;
    /// Adds its state to `h` after the world's.
    fn hash(&self, world: &World, h: &mut Hasher);
    /// Its state as bytes, all the coming steps read of it (the world saves its own).
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    fn save_state(&self) -> Result<Vec<u8>, String>;
    /// Reads [`Crew::save_state`]'s bytes back into a crew built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a crew's save; the crew is then part read, and is not to be stepped.
    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String>;
    /// The craft that the player is aboard of, if this is the scene's first crew.
    fn aboard(&self) -> Option<BodyId> {
        None
    }
    /// Adds what its craft did to `out`.
    fn count(&self, world: &World, out: &mut Count);
    /// Adds what its craft move that is no body of the world's to `out`, for a drawing.
    fn show(&self, _world: &World, _out: &mut Seen) {}
}

/// A scene: one world, maybe a sea, and its crews.
pub struct Scene {
    pub(super) world: World,
    pub(super) sea: Option<Sea>,
    pub(super) crews: Vec<Box<dyn Crew>>,
    pub(super) steps: u64,
    /// Whether what is far from the player is simplified.
    pub(super) tiers: Tiers,
}

impl Scene {
    /// An empty world under `sea`.
    #[must_use]
    pub fn new(sea: Option<Sea>) -> Self {
        let world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        Self { world, sea, crews: Vec::new(), steps: 0, tiers: Tiers::asked() }
    }

    /// The world, to build crews in.
    pub const fn world_mut(&mut self) -> &mut World {
        &mut self.world
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// The sea, if it has one.
    #[must_use]
    pub const fn sea(&self) -> Option<&Sea> {
        self.sea.as_ref()
    }

    /// Simplifies what is far from the player, or nothing.
    pub const fn set_tiers(&mut self, tiers: Tiers) {
        self.tiers = tiers;
    }

    /// Adds a crew; crews load in the order they were added.
    pub fn add(&mut self, crew: Box<dyn Crew>) {
        self.crews.push(crew);
    }

    /// What its crews' craft move beside their bodies.
    #[must_use]
    pub fn seen(&self) -> Seen {
        let mut out = Seen::default();
        self.crews.iter().for_each(|crew| crew.show(&self.world, &mut out));
        out
    }

    /// The simulation's time.
    #[must_use]
    pub fn now(&self) -> Seconds {
        time(self.steps)
    }

    /// Goes on with the sea in the state `sea`, its waves the same ones.
    pub fn follow(&mut self, sea: &SeaState) {
        let mut next = Sea::of(sea);
        next.frame = next.ocean.frame(self.now());
        self.sea = Some(next);
    }

    /// One 240 Hz step.
    pub fn step(&mut self) -> FleetSplit {
        self.step_in(None)
    }

    /// The sea of this frame, if it is a new one, and each crew's loads for the step.
    fn load_in(&mut self, air: Option<&Air<'_>>) -> FleetSplit {
        let now = self.now();
        let started = Instant::now();
        if self.steps.is_multiple_of(u64::from(PER_FRAME))
            && let Some(sea) = &mut self.sea
        {
            sea.frame = sea.ocean.frame(now);
        }
        let mut split = FleetSplit { water: started.elapsed().as_secs_f64() * 1e3, ..FleetSplit::default() };
        let aboard = self.crews.first().filter(|_| self.tiers == Tiers::Reduced).and_then(|crew| crew.aboard());
        let eye = aboard.and_then(|body| self.world.pose(body)).map(|pose| pose.position);
        let step = Step { number: self.steps, now, sea: self.sea.as_ref(), air, eye };
        for crew in &mut self.crews {
            split.add(crew.load(&mut self.world, &step));
        }
        split
    }

    /// One 240 Hz step in `air`, if a weather blows on the scene.
    pub fn step_in(&mut self, air: Option<&Air<'_>>) -> FleetSplit {
        // On every thread: the step of a small world leaves the calling thread a pool of its own (`kn_physics::wide`), and
        // the craft, few as they are, were loaded one after another on it.
        let mut split = kn_physics::wide(|| self.load_in(air));
        let started = Instant::now();
        self.world.step();
        self.steps += 1;
        split.physics += started.elapsed().as_secs_f64() * 1e3;
        split
    }
}

impl AirWaterScene for Scene {
    fn frame(&mut self) -> FleetSplit {
        let mut sum = FleetSplit::default();
        for _ in 0..PER_FRAME {
            sum.add(self.step());
        }
        sum
    }

    fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        h.world(&self.world);
        for crew in &self.crews {
            crew.hash(&self.world, &mut h);
        }
        h.finish()
    }

    fn tally(&self) -> Tally {
        let mut count = Count::default();
        for crew in &self.crews {
            crew.count(&self.world, &mut count);
        }
        Tally { speed: count.speed / count.craft.max(1.0), flooded: count.flooded, awash: count.awash }
    }

    fn significant_height(&self) -> Meters {
        self.sea.as_ref().map_or(Meters::new(0.0), Sea::significant_height)
    }
}
