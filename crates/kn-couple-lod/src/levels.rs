//! The level-of-detail manager joined to the step (`docs/design/lod.md` §4; plan 1.37): at each 60 Hz frame boundary,
//! before the step's [`crate::Phase::Read`], the builds due at this tick are taken up, the manager evaluates every
//! entity, and the builds it asks for start off the simulation's threads. What a tier change does to the world (the
//! island rates, the joint locks and the atomic swap of a prepared model) is the mechanical LOD's (plan 1.38); here the
//! caller is given the changes and the builds to apply.

use std::collections::BTreeMap;

use kn_lod_core::{SimEntityId, SimLod, WorkUnits};
use kn_lod_manager::{Evaluation, Inputs, Job, Kept, Manager, PrepKind, PrepPool};

/// Master ticks in a 60 Hz frame.
const FRAME_TICKS: u64 = 4;

/// The manager and its preparation pool, building results of type `T`.
pub struct Levels<T: Send + 'static> {
    /// The manager.
    pub manager: Manager,
    prep: PrepPool<T>,
    /// The tier each pending build prepares, by job.
    building: BTreeMap<u64, (SimEntityId, SimLod)>,
}

/// What a save keeps of [`Levels`]: what the manager holds of its entities, and each build not yet taken up with the entity and the tier it
/// prepares.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct LevelsSave {
    manager: Vec<Kept>,
    jobs: Vec<(Job, SimLod)>,
    next: u64,
}

/// What a frame boundary did.
pub struct Boundary<T> {
    /// The builds taken up at this tick, in job order, each with the tier it prepared (`None` if its work failed).
    pub built: Vec<(Job, SimLod, Option<T>)>,
    /// The manager's evaluation.
    pub evaluation: Evaluation,
}

impl<T: Send + 'static> Levels<T> {
    /// A manager spending `budget` a frame, with `threads` preparation workers.
    #[must_use]
    pub fn new(budget: WorkUnits, threads: usize) -> Self {
        Self { manager: Manager::new(budget), prep: PrepPool::new(threads), building: BTreeMap::new() }
    }

    /// At master tick `tick`: nothing between frame boundaries; at one, the builds due taken up (and their tiers
    /// marked ready), the evaluation, and the builds it asks for started, `build` giving each one's kind and work.
    pub fn boundary<W>(
        &mut self,
        tick: u64,
        (anchor, inputs): ([i64; 3], &[(SimEntityId, Inputs)]),
        mut build: impl FnMut(SimEntityId, SimLod) -> (PrepKind, W),
    ) -> Option<Boundary<T>>
    where
        W: FnOnce() -> T + Send + 'static,
    {
        if !tick.is_multiple_of(FRAME_TICKS) {
            return None;
        }
        let mut built = Vec::new();
        for (job, result) in self.prep.take_up(tick) {
            if let Some((entity, tier)) = self.building.remove(&job.id) {
                if result.is_some() {
                    self.manager.prepared(entity, tier);
                }
                built.push((job, tier, result));
            }
        }
        let evaluation = self.manager.evaluate(tick, anchor, inputs);
        for &(entity, tier) in &evaluation.prefetch {
            if self.building.values().any(|&(e, t)| e == entity && t == tier) {
                continue;
            }
            let (kind, work) = build(entity, tier);
            let job = self.prep.ask(entity, kind, tick, work);
            self.building.insert(job.id, (entity, tier));
        }
        Some(Boundary { built, evaluation })
    }

    /// Waits for every build due by tick `by` ([`PrepPool::wait`]).
    pub fn wait(&mut self, by: u64) {
        self.prep.wait(by);
    }

    /// What a save keeps: the manager and the builds under way, not their results.
    #[must_use]
    pub fn save(&self) -> LevelsSave {
        let (jobs, next) = self.prep.waiting();
        let tier = |j: &Job| self.building.get(&j.id).map(|&(_, tier)| (*j, tier));
        LevelsSave { manager: self.manager.kept(), jobs: jobs.iter().filter_map(tier).collect(), next }
    }

    /// Goes back to `save`, each build it had under way run again (`build` giving its work, from what the entity was
    /// when it was asked for) and taken up at the tick it was to be. Whether the save was of the entities registered
    /// here; nothing changes where not.
    pub fn restore<W>(&mut self, save: LevelsSave, mut build: impl FnMut(SimEntityId, SimLod) -> W) -> bool
    where
        W: FnOnce() -> T + Send + 'static,
    {
        if !self.manager.restore(&save.manager) {
            return false;
        }
        self.building = save.jobs.iter().map(|(job, tier)| (job.id, (job.entity, *tier))).collect();
        let jobs = save.jobs.into_iter().map(|(job, tier)| {
            let work: Box<dyn FnOnce() -> T + Send> = Box::new(build(job.entity, tier));
            (job, work)
        });
        self.prep.resume(jobs.collect(), save.next);
        true
    }
}
