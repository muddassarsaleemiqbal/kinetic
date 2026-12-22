//! A rubber band on its wheels (`tracks.md` §6.2): its tension is its cords' stretch, its drum drives it by friction, and
//! its cords snap.
//!
//! Its wheels keep the loop's length, so the drive shares its force between its two runs: `T₁ + T₂ = 2 T₀`, the tight one
//! `T₀ + F / 2`, where a steel chain's slack run keeps the static tension whatever it pulls. What cuts a band cuts it at
//! one place: the loop is as stiff as before and as weak as the cords left there.
//!
//! Clay or loam wet enough to smear comes round onto the drum with the band, whether it packs there or flows, and dry
//! ground wipes it off again as fast: all but `1/e` of either in one run of the whole band.

use kn_terrain_soil::SoilKind;
use kn_track::rubber::Cords;
use kn_track::running::{Spans, spans};
use kn_units::{Newtons, Radians};

use super::super::Drum;
use super::Guides;

/// The saturation from which clay and loam smear: from where clay sticks (`kn_terrain_soil::sticks`).
const SMEARS: f64 = 0.65;

/// What of a track is a rubber band's.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Belt {
    /// The friction of the drum that drives it, dry and with wet clay on it; `None` for a sprocket's teeth.
    drum: Option<[f64; 2]>,
    /// The share of the drum smeared with mud, and whether the band runs through more of it.
    mud: f64,
    muddy: bool,
    /// The share of its cords cut through at its weakest place, and whether the rest have snapped there.
    cut: f64,
    snapped: bool,
}

impl Belt {
    /// Whether the tighter run now breaks `cords` where they are cut.
    pub(super) fn breaks(&mut self, cords: Option<Cords>, run: &Spans) -> bool {
        let tight = run.top.max(run.ground);
        self.snapped = cords.is_some_and(|c| tight > c.strength * (1.0 - self.cut));
        self.snapped
    }

    /// The soil it runs through from now on.
    pub(super) const fn stand_in(&mut self, kind: SoilKind, saturation: f64) {
        self.muddy = matches!(kind, SoilKind::Clay | SoilKind::Loam) && saturation >= SMEARS;
    }

    /// `runs` runs of its whole length: mud comes round onto its drum, or is wiped off it.
    pub(super) fn ride(&mut self, runs: f64) {
        let to = if self.muddy { 1.0 } else { 0.0 };
        self.mud += (to - self.mud) * (1.0 - libm::exp(-runs));
    }

    /// Its drum wiped clean.
    pub(super) const fn wipe(&mut self) {
        self.mud = 0.0;
    }

    /// A new band.
    pub(super) const fn mend(&mut self) {
        self.cut = 0.0;
        self.snapped = false;
    }
}

impl Guides {
    /// The same guides with the band driven by friction, `dry` on its drum and `wet` once mud is smeared over it.
    #[must_use]
    pub const fn on_a_drum(mut self, dry: f64, wet: f64) -> Self {
        self.belt.drum = Some([dry, wet]);
        self
    }

    /// The drum as it is now, for [`crate::Track::set_drum`]: the band's tension on it, and the mud between them.
    #[must_use]
    pub fn drum(&self) -> Option<Drum> {
        let [dry, wet] = self.belt.drum?;
        let friction = dry + (wet - dry) * self.belt.mud;
        Some(Drum { tension: self.settled.tension, wrap: Radians::new(core::f64::consts::PI), friction })
    }

    /// A sharp rock cuts through `share` of its band's cords where it is cut worst: they hold as much less there.
    pub fn cut(&mut self, share: f64) {
        self.belt.cut = (self.belt.cut + share).clamp(0.0, 1.0);
    }

    /// Whether its band has snapped.
    #[must_use]
    pub const fn snapped(&self) -> bool {
        self.belt.snapped
    }

    /// The runs' tensions under the thrust of the last step.
    pub(super) fn runs(&self) -> Spans {
        let still = self.settled.tension;
        let shared = if self.gear.cords.is_some() { 0.5 * self.thrust.abs() } else { 0.0 };
        spans((still - Newtons::new(shared)).max(Newtons::new(0.0)), Newtons::new(self.thrust))
    }
}
