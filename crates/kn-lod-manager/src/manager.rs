//! The manager: each 60 Hz evaluation scores every entity, holds the pinned at LOD0, proposes each one's tier through
//! the bands, keeps the total within the work-unit budget and takes the changes the frame allows (`lod.md` §3, §4.1).

use kn_lod_core::{PinMask, SimEntityId, SimLod, TierCosts, WorkUnits};

use crate::queue::{Change, Urgency, take};
use crate::score::Seen;

/// What the simulation tells the manager of an entity each evaluation.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Inputs {
    /// Where it is, seen from the player.
    pub seen: Seen,
    /// Its pins.
    pub pins: PinMask,
    /// Whether it has a driver on a route, which LOD3 needs.
    pub route: bool,
    /// Whether it is asleep.
    pub asleep: bool,
}

/// One registered entity.
#[derive(Clone, Copy, Debug)]
struct Entry {
    id: SimEntityId,
    costs: TierCosts,
    /// What one tier change costs, work units.
    switch: WorkUnits,
    current: SimLod,
    /// The tick of its last change.
    since: u64,
    /// The finest tier whose heavy data is ready (a full model when it is LOD1 or finer).
    prepared: SimLod,
}

/// What an evaluation did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Evaluation {
    /// The changes made this frame, in the order taken.
    pub taken: Vec<Change>,
    /// The changes wanted that the frame's allowance left for later.
    pub deferred: Vec<Change>,
    /// Off-thread builds to start: an entity, and the tier to prepare.
    pub prefetch: Vec<(SimEntityId, SimLod)>,
    /// Entities whose heavy data, prepared as they came near, was never used and is wanted no more: to be dropped.
    pub evicted: Vec<SimEntityId>,
    /// The total cost a frame at the tiers now held.
    pub total: WorkUnits,
}

/// The LOD manager.
pub struct Manager {
    entries: Vec<Entry>,
    budget: WorkUnits,
}

/// Whether going from `from` to `to` needs heavy data prepared off-thread: into LOD1 from LOD2 or coarser (the full
/// factorisation and frame), and into LOD2 from LOD3 (the reduced tree).
fn needs_prep(from: SimLod, to: SimLod) -> bool {
    (to <= SimLod::Reduced && from >= SimLod::Lumped) || (to == SimLod::Lumped && from >= SimLod::Statistical)
}

impl Manager {
    /// A manager spending `budget` a frame, the cap saved with the world (`SIM_BUDGET_WU` on the base M4).
    #[must_use]
    pub const fn new(budget: WorkUnits) -> Self {
        Self { entries: Vec::new(), budget }
    }

    /// Registers an entity at `tier` with its costs a frame at each tier and the cost of one change. Its heavy data
    /// is taken as ready for the tier it starts at.
    pub fn add(&mut self, id: SimEntityId, (costs, switch): (TierCosts, WorkUnits), tier: SimLod) {
        let entry = Entry { id, costs, switch, current: tier, since: 0, prepared: tier };
        match self.entries.binary_search_by_key(&id, |e| e.id) {
            Ok(i) => {
                if let Some(e) = self.entries.get_mut(i) {
                    *e = entry;
                }
            }
            Err(i) => self.entries.insert(i, entry),
        }
    }

    /// Takes an entity out.
    pub fn remove(&mut self, id: SimEntityId) {
        self.entries.retain(|e| e.id != id);
    }

    /// Marks `tier`'s heavy data ready for an entity: what a prepared job's take-up tells it.
    pub fn prepared(&mut self, id: SimEntityId, tier: SimLod) {
        if let Some(e) = self.entries.iter_mut().find(|e| e.id == id) {
            e.prepared = e.prepared.min(tier);
        }
    }

    /// An entity's tier now.
    #[must_use]
    pub fn tier(&self, id: SimEntityId) -> Option<SimLod> {
        self.entries.iter().find(|e| e.id == id).map(|e| e.current)
    }

    /// The budget a frame.
    #[must_use]
    pub const fn budget(&self) -> WorkUnits {
        self.budget
    }

    /// Gives it `budget` a frame from now on: what a scene with several managers leaves this one after the others. It must
    /// follow from the simulation's own state, as every input here does.
    pub const fn set_budget(&mut self, budget: WorkUnits) {
        self.budget = budget;
    }

    /// One 60 Hz evaluation at master tick `tick`, the player at `anchor` (mm), with each entity's inputs in any
    /// order (an entity given none is left where it is). Applies and gives the changes the frame allows.
    pub fn evaluate(&mut self, tick: u64, anchor: [i64; 3], inputs: &[(SimEntityId, Inputs)]) -> Evaluation {
        let plan = if inputs.is_sorted_by_key(|(id, _)| *id) {
            self.plan(tick, anchor, inputs)
        } else {
            let mut inputs = inputs.to_vec();
            inputs.sort_by_key(|(id, _)| *id);
            self.plan(tick, anchor, &inputs)
        };
        let mut out = Evaluation { prefetch: plan.prefetch, evicted: plan.evicted, ..Evaluation::default() };
        for e in self.entries.iter_mut().filter(|e| out.evicted.binary_search(&e.id).is_ok()) {
            e.prepared = e.current;
        }
        let (taken, deferred) = take(plan.changes);
        for c in &taken {
            if let Some(e) = self.entries.iter_mut().find(|e| e.id == c.entity) {
                e.current = c.to;
                e.since = tick;
                // Below LOD1 the heavy buffers are evicted (§8.2 item 6): they must be prepared again.
                if c.to >= SimLod::Lumped && c.to != SimLod::Asleep {
                    e.prepared = e.prepared.max(c.to);
                }
            }
        }
        out.total = self.entries.iter().fold(WorkUnits(0), |sum, e| sum + e.costs.at(e.current));
        (out.taken, out.deferred) = (taken, deferred);
        out
    }
}

/// An evaluation's plan before the frame's allowance: the changes wanted and the builds to start.
struct Plan {
    changes: Vec<Change>,
    prefetch: Vec<(SimEntityId, SimLod)>,
    /// In the order of the entities.
    evicted: Vec<SimEntityId>,
}

/// One entity's place in a plan.
#[derive(Clone, Copy)]
struct Slot {
    index: usize,
    /// Its place among the inputs.
    input: usize,
    priority: u32,
    pinned: bool,
    route: bool,
    to: SimLod,
    urgency: Urgency,
}

mod keep;
mod plan;

pub use keep::Kept;
