//! Where a step's time went.

/// Where one step's time went, wall clock, ms.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Split {
    /// The multibody world's step.
    pub physics: f64,
    /// The networks' solves and commits.
    pub networks: f64,
    /// The ports: sensing, drive lines, settling.
    pub coupling: f64,
    /// The scene's own work before the step: its controls, and scene I's weld solves.
    pub control: f64,
    /// Whether a switch, fuse, relay, breaker or fault changed the networks' topology this step.
    pub event: bool,
}

impl Split {
    /// The step's whole time.
    #[must_use]
    pub fn total(&self) -> f64 {
        self.physics + self.networks + self.coupling + self.control
    }

    /// Adds another step's.
    pub fn add(&mut self, other: &Self) {
        self.physics += other.physics;
        self.networks += other.networks;
        self.coupling += other.coupling;
        self.control += other.control;
        self.event |= other.event;
    }
}
