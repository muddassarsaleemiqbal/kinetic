//! The transition queue (`lod.md` §4.1): the tier changes an evaluation wants, taken by urgency and priority within
//! each frame's work-unit allowances.

use kn_lod_core::{MAX_TRANSITION_WU, SimEntityId, SimLod, WorkUnits};

/// What a demotion may use of the transition allowance a frame.
pub const DEMOTION_WU: WorkUnits = WorkUnits(1_600);

/// How urgent a change is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Urgency {
    /// Now, on this step: a synchronous pin, a wake, a budget demotion, a sleep.
    Now,
    /// A promotion, within [`MAX_TRANSITION_WU`] a frame.
    Promotion,
    /// A demotion by the bands, within [`DEMOTION_WU`] and what promotions left.
    Demotion,
}

/// One tier change.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Change {
    /// The entity.
    pub entity: SimEntityId,
    /// The tier it leaves.
    pub from: SimLod,
    /// The tier it goes to.
    pub to: SimLod,
    /// How urgent it is.
    pub urgency: Urgency,
    /// The entity's priority, the order within an urgency.
    pub priority: u32,
    /// What the change itself costs, work units.
    pub cost: WorkUnits,
}

/// Takes the changes this frame allows, in `(urgency, priority, entity)` order: every urgent one; promotions within
/// the allowance; demotions within what is left and at most [`DEMOTION_WU`] together; and a promotion or a demotion too
/// big for its allowance only into an otherwise empty frame, or it would never fit. Gives the taken and the deferred.
#[must_use]
pub fn take(mut changes: Vec<Change>) -> (Vec<Change>, Vec<Change>) {
    changes.sort_by_key(|c| (c.urgency, c.priority, c.entity));
    let (mut taken, mut deferred) = (Vec::new(), Vec::new());
    let (mut spent, mut demoted) = (WorkUnits(0), WorkUnits(0));
    for c in changes {
        let fits = match c.urgency {
            Urgency::Now => true,
            Urgency::Promotion => spent + c.cost <= MAX_TRANSITION_WU || spent == WorkUnits(0),
            Urgency::Demotion => {
                (spent + c.cost <= MAX_TRANSITION_WU && demoted + c.cost <= DEMOTION_WU) || spent == WorkUnits(0)
            }
        };
        if fits {
            if c.urgency == Urgency::Demotion {
                demoted += c.cost;
            }
            if c.urgency != Urgency::Now {
                spent += c.cost;
            }
            taken.push(c);
        } else {
            deferred.push(c);
        }
    }
    (taken, deferred)
}
