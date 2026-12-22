//! The manager's state for a save: every entity's tier, when it last changed and what is prepared for it. What an entity
//! costs is the scene's to register again, as it was when the manager was built.

use kn_lod_core::{SimEntityId, SimLod};

use super::Manager;

/// One entity's kept state.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Kept {
    /// The entity.
    pub id: SimEntityId,
    /// Its tier.
    pub tier: SimLod,
    /// The tick of its last change.
    pub since: u64,
    /// The finest tier whose heavy data is ready.
    pub prepared: SimLod,
}

impl Manager {
    /// Every entity's state, in the order of their ids.
    #[must_use]
    pub fn kept(&self) -> Vec<Kept> {
        let kept = |e: &super::Entry| Kept { id: e.id, tier: e.current, since: e.since, prepared: e.prepared };
        self.entries.iter().map(kept).collect()
    }

    /// Takes back what [`Manager::kept`] gave, on a manager with the same entities registered. Whether it had them all
    /// and no other; it is left as it was where not.
    pub fn restore(&mut self, kept: &[Kept]) -> bool {
        if kept.len() != self.entries.len() || self.entries.iter().zip(kept).any(|(e, k)| e.id != k.id) {
            return false;
        }
        for (e, k) in self.entries.iter_mut().zip(kept) {
            (e.current, e.since, e.prepared) = (k.tier, k.since, k.prepared);
        }
        true
    }
}
