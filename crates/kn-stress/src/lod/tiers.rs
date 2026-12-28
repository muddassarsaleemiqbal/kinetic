//! Whether a scene simplifies what the player is far from, or runs all of it in full: the twin its tests hold it to, and the second
//! figure that every budget keeps beside the first (`docs/roadmap/phase-1-gate.md`, F1).

use std::sync::atomic::{AtomicBool, Ordering};

/// What of a scene is simplified.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Tiers {
    /// What the player is far from, or what does not happen near them.
    Reduced,
    /// Nothing: every thing on every tick.
    Whole,
}

/// Whether the bench asked for whole scenes.
static WHOLE: AtomicBool = AtomicBool::new(false);

impl Tiers {
    /// What a scene built by its name is built with: simplified, unless the bench asked otherwise ([`Self::ask_whole`]).
    #[must_use]
    pub fn asked() -> Self {
        if WHOLE.load(Ordering::Relaxed) { Self::Whole } else { Self::Reduced }
    }

    /// Has every scene built by its name from now on run whole: for `kn-forge --whole`, whose one scene is all its process builds.
    pub fn ask_whole() {
        WHOLE.store(true, Ordering::Relaxed);
    }
}
