//! What a person sets the testers to while they run.

use std::sync::{Arc, Mutex, PoisonError};

use kn_physics::{BodyId, JointId};

/// What a person sets.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Setting {
    /// The tyre's load, kN; the tracks carry `HEAVIER` times as much.
    pub load: f64,
    /// The tyre's gauge pressure, bar.
    pub bar: f64,
    /// The slip they are driven at: how much slower they go than their rims or their shoes run.
    pub slip: f64,
}

impl Setting {
    /// What a 120 kW tractor's rear tyre works at.
    pub(super) const FIRST: Self = Self { load: 35.0, bar: 1.2, slip: 0.15 };
    const LEAST: Self = Self { load: 15.0, bar: 0.4, slip: -0.2 };
    const MOST: Self = Self { load: 60.0, bar: 2.4, slip: 0.6 };

    /// Changed by so many steps of 5 kN, 0.2 bar and 5 %, within what the tyre stands.
    #[must_use]
    pub fn stepped(self, [load, bar, slip]: [f64; 3]) -> Self {
        let (least, most) = (Self::LEAST, Self::MOST);
        Self {
            load: (self.load + 5.0 * load).clamp(least.load, most.load),
            bar: (self.bar + 0.2 * bar).clamp(least.bar, most.bar),
            slip: (self.slip + 0.05 * slip).clamp(least.slip, most.slip),
        }
    }
}

/// A crawler under test: its hull, and its hubs, the left (−z) one first.
#[derive(Clone, Debug)]
pub struct Tracked {
    /// Its hull.
    pub hull: BodyId,
    /// Its sprockets' joints on it.
    pub hubs: Vec<JointId>,
}

/// The testers' dials, for a person to set them by.
#[derive(Clone, Debug)]
pub struct Dials {
    set: Arc<Mutex<Setting>>,
    tracked: Vec<Tracked>,
}

impl Dials {
    /// Dials at the first setting.
    pub(super) fn new() -> Self {
        Self { set: Arc::new(Mutex::new(Setting::FIRST)), tracked: Vec::new() }
    }

    /// With the crawlers they are the dials of.
    pub(super) fn with(self, tracked: Vec<Tracked>) -> Self {
        Self { tracked, ..self }
    }

    /// The crawlers under test, for drawing their tracks (they are [`super::TRACKS`]).
    #[must_use]
    pub fn tracked(&self) -> &[Tracked] {
        &self.tracked
    }

    /// What they are set to.
    #[must_use]
    pub fn read(&self) -> Setting {
        *self.set.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Sets them.
    pub fn set(&self, to: Setting) {
        *self.set.lock().unwrap_or_else(PoisonError::into_inner) = to;
    }
}
