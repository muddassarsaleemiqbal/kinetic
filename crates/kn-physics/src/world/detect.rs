//! Contact detection for a step: the broad phase's candidate pairs and the narrow phase's points (`kn-contact`),
//! over each body as it was at the step's start (`now.rs`).

use kn_body::profile::phase;

use super::World;

impl World {
    /// Candidate pairs (lower body first), sorted: their bounds overlap, at least one side is awake, and no joint
    /// joins them and they are not told to ignore each other.
    pub(crate) fn broad_phase(&mut self) -> Vec<(usize, usize)> {
        let mut broad = core::mem::take(&mut self.broad);
        let mut now = core::mem::take(&mut self.now);
        let world: &Self = self;
        let dt = world.settings.step.value();
        phase("broad.bounds", || broad.refresh(&mut now, &world.bodies, world.moves, dt, |b| world.now_of(b)));
        self.now = now;
        let pairs = broad.pairs(&self.now, &self.jointed, &self.ignored, &self.groups);
        self.broad = broad;
        pairs
    }

    /// Contact points for every candidate pair, warm-started from last step's points with the same features.
    pub(crate) fn narrow_phase(&mut self, pairs: &[(usize, usize)]) {
        let dt = self.settings.step.value();
        kn_contact::narrow_phase(&mut self.contacts, &mut self.spare_contacts, pairs, &self.now, &self.bodies, dt);
    }
}
