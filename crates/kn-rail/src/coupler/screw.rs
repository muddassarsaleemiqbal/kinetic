//! The UIC screw coupling.

use kn_units::{Meters, Newtons, NewtonsPerMeter};

/// Ultimate over proof load (`rail.md` §5.1).
const BREAK: f64 = 1.25;

/// A screw coupling.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Screw {
    /// Its slack as screwed up, 0 to 30 mm.
    pub slack: Meters,
    /// Its drawgear's stiffness, 2.5 to 4 MN/m.
    pub stiffness: NewtonsPerMeter,
    /// Its proof load, 850 kN standard or 1,350 kN heavy.
    pub proof: Newtons,
}

impl Screw {
    /// Its pull at extension `extension` past the hooks' touching: none in its slack or in compression.
    #[must_use]
    pub fn force(&self, extension: Meters) -> Newtons {
        Newtons::new(self.stiffness.value() * (extension.value() - self.slack.value()).max(0.0))
    }

    /// Whether `pull` breaks it.
    #[must_use]
    pub fn breaks(&self, pull: Newtons) -> bool {
        pull.value() > BREAK * self.proof.value()
    }
}
