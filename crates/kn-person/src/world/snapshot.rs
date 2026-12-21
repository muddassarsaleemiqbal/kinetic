//! The read-only view of the person world for the renderer and the sound (`person.md` §4).

use kn_math::DVec3;
use kn_person_crowd::AgentId;
use kn_person_physio::Readout;

use crate::input::{Intent, Look};

/// One person as the renderer and the sound see them: where they look, what they asked for, and physiology's cues
/// (breath, mist, the cold's shiver, fatigue's sway).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PersonView {
    /// Where they look.
    pub look: Look,
    /// What their input asked this step.
    pub intent: Intent,
    /// Their physiology.
    pub readout: Readout,
}

/// One kinematic crowd walker, for the instanced crowd's buffer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CrowdInstance {
    /// Who.
    pub id: AgentId,
    /// The ground point under them.
    pub position: DVec3,
    /// Their heading, radians about +y from +x.
    pub heading: f64,
    /// Their gait's phase, [0, 1), for the baked walk cycle.
    pub phase: f64,
}

/// Everything the renderer and the sound read of the person world at one step.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Snapshot {
    /// The step it was taken at.
    pub step: u64,
    /// The people, in `PersonId` order.
    pub people: Vec<PersonView>,
    /// The kinematic crowd, in id order.
    pub crowd: Vec<CrowdInstance>,
}
