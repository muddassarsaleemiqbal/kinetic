//! What every damage scene is made of (`damage-wear.md` §5): crews of damaged and wearing things in one shared world.
//! Each 240 Hz step every crew puts its loads and rows on the world (crush rows, a burst line's jet), the world steps,
//! and each crew reads back what happened; each 60 Hz frame, before its first step, every crew runs its damage
//! (fires, steel heating, structure checks, impacts); once a second its wear.

use std::time::Instant;

use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_units::Seconds;

use crate::hash::Hasher;

/// Physics steps a second.
pub const STEPS: u32 = 240;
/// Physics steps a 60 fps frame.
pub const PER_FRAME: u32 = 4;
/// Standard gravity, m/s².
pub const GRAVITY: f64 = 9.80665;

/// The step a crew works for.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Step {
    /// Its number from the start.
    pub number: u64,
    /// Its time.
    pub now: Seconds,
}

impl Step {
    /// Whether this step begins a 60 Hz frame.
    #[must_use]
    pub fn frame(&self) -> bool {
        self.number.is_multiple_of(u64::from(PER_FRAME))
    }

    /// Whether this step begins a second.
    #[must_use]
    pub fn second(&self) -> bool {
        self.number.is_multiple_of(u64::from(STEPS))
    }

    /// Which of the second's sixty frames this step begins, if it begins one: a crew spreads its 1 Hz wear over them.
    #[must_use]
    pub fn frame_in_second(&self) -> Option<u64> {
        self.frame().then(|| (self.number % u64::from(STEPS)) / u64::from(PER_FRAME))
    }
}

/// A step's or a frame's time by solver, ms.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DamageSplit {
    /// The damage and wear crates' own work.
    pub damage: f64,
    /// The physics world's step.
    pub physics: f64,
    /// The crews' networks' steps.
    pub networks: f64,
}

impl DamageSplit {
    /// Adds `other`.
    pub fn add(&mut self, other: Self) {
        self.damage += other.damage;
        self.physics += other.physics;
        self.networks += other.networks;
    }
}

/// What a scene's things did, summed over its crews.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Count {
    /// Fires burning.
    pub burning: usize,
    /// Welds broken, or panes of glass broken.
    pub broken: usize,
    /// Lines leaking or burst.
    pub leaking: usize,
    /// Cells run away, or vehicles run away down a hill.
    pub runaway: usize,
    /// The hottest steel or brake disc, °C.
    pub hottest: f64,
    /// Brakes past their fade.
    pub faded: usize,
    /// Filters mostly bypassed.
    pub bypassed: usize,
    /// Bearings spalling or seized.
    pub failing: usize,
    /// Cables whose insulation has broken down.
    pub insulation: usize,
    /// Fatigue hot-spots with a visible crack.
    pub cracked: usize,
    /// Fatigue hot-spots broken through.
    pub fractured: usize,
    /// The deepest corrosion loss, mm.
    pub corroded: f64,
    /// The highest Miner sum of any hot-spot.
    pub miner: f64,
    /// Crush zones that have folded.
    pub crushed: usize,
    /// Crush zones folded to the end, so a rigid stop took the rest.
    pub bottomed: usize,
    /// Fuses blown.
    pub fuses: usize,
    /// Panels dented.
    pub dented: usize,
    /// Columns buckled.
    pub buckled: usize,
    /// Parts of a structure fallen from where they stood.
    pub fallen: usize,
}

/// A crew of damaged or wearing things in a shared world.
pub trait Crew: Send + Sync {
    /// Its damage for the coming 60 Hz frame (`step.frame()`), its wear once a second (`step.second()`, or spread
    /// over the second's frames), and its loads and rows for the coming step. Returns the time it spent stepping its
    /// networks, ms, which the scene counts apart from the damage.
    fn load(&mut self, world: &mut World, step: &Step) -> f64;
    /// Reads back what the world did over the step.
    fn settle(&mut self, world: &World, step: &Step);
    /// Skips `elapsed` of calendar time in closed form (a fatigue or corrosion time skip); nothing by default.
    fn skip(&mut self, elapsed: Seconds) {
        let _ = elapsed;
    }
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
    /// Adds what its things did to `out`.
    fn count(&self, world: &World, out: &mut Count);
}

/// A scene: one world and its crews.
pub struct Scene {
    pub(super) world: World,
    pub(super) crews: Vec<Box<dyn Crew>>,
    pub(super) steps: u64,
}

impl Default for Scene {
    fn default() -> Self {
        Self::new()
    }
}

impl Scene {
    /// An empty world under gravity.
    #[must_use]
    pub fn new() -> Self {
        let world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        Self { world, crews: Vec::new(), steps: 0 }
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

    /// Adds a crew; crews work in the order they were added.
    pub fn add(&mut self, crew: Box<dyn Crew>) {
        self.crews.push(crew);
    }

    /// The simulation's time.
    #[must_use]
    pub fn now(&self) -> Seconds {
        Seconds::new(crate::time_of(self.steps, 1.0 / f64::from(STEPS)))
    }

    /// One 240 Hz step.
    pub fn step(&mut self) -> DamageSplit {
        let step = Step { number: self.steps, now: self.now() };
        let started = Instant::now();
        let mut networks = 0.0;
        for crew in &mut self.crews {
            networks += crew.load(&mut self.world, &step);
        }
        let damage = started.elapsed().as_secs_f64() * 1e3 - networks;
        let mut split = DamageSplit { damage, physics: 0.0, networks };
        let started = Instant::now();
        self.world.step();
        split.physics = started.elapsed().as_secs_f64() * 1e3;
        let started = Instant::now();
        for crew in &mut self.crews {
            crew.settle(&self.world, &step);
        }
        split.damage += started.elapsed().as_secs_f64() * 1e3;
        self.steps += 1;
        split
    }

    /// Skips `elapsed` of calendar time for every crew; gives the time it took, ms.
    pub fn skip(&mut self, elapsed: Seconds) -> f64 {
        let started = Instant::now();
        for crew in &mut self.crews {
            crew.skip(elapsed);
        }
        started.elapsed().as_secs_f64() * 1e3
    }

    /// One 60 fps frame: its four steps.
    pub fn frame(&mut self) -> DamageSplit {
        let mut sum = DamageSplit::default();
        for _ in 0..PER_FRAME {
            sum.add(self.step());
        }
        sum
    }

    /// Its state's hash: the world, then each crew.
    #[must_use]
    pub fn hash(&self) -> u64 {
        let mut h = Hasher::default();
        h.world(&self.world);
        for crew in &self.crews {
            crew.hash(&self.world, &mut h);
        }
        h.finish()
    }

    /// What its things did.
    #[must_use]
    pub fn count(&self) -> Count {
        let mut out = Count::default();
        for crew in &self.crews {
            crew.count(&self.world, &mut out);
        }
        out
    }
}
