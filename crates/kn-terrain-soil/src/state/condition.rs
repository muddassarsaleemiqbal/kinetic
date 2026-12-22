//! The state the weather has left a soil in, and what the soil is in it: Wong's wet rows, the hold of damp sand, and frost.

use kn_units::{Meters, Pascals, Radians};

use super::freeze::frozen_cohesion;
use super::moisture::{wet_strength, wetted};
use super::stick::adhesion;
use super::water::damp_hold;
use crate::{Bekker, SoilKind, SoilParams};

/// The thickness of frozen ground that carries as ground frozen right down does (`terrain.md` §3.6: 0.15 m makes a haul road of a bog).
const BEARS: f64 = 0.15;
/// The most frost stiffens the ground's sinkage by (`terrain.md` §3.6: 20 to 100 times).
const STIFFEST: f64 = 100.0;

/// How wet a cell of ground is and where the frost in it lies.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Condition {
    /// Its saturation, 0 to 1.
    pub saturation: f64,
    /// How deep the frost reaches; nothing for ground with none.
    pub frozen: Meters,
    /// How deep it has thawed again from the top.
    pub thawed: Meters,
    /// How far under freezing the frozen ground is, K.
    pub chill: f64,
}

impl Condition {
    /// Ground at `saturation` with no frost in it.
    #[must_use]
    pub const fn wet(saturation: f64) -> Self {
        Self { saturation, frozen: Meters::new(0.0), thawed: Meters::new(0.0), chill: 0.0 }
    }

    /// How thick the frozen ground is.
    #[must_use]
    pub fn frost(&self) -> Meters {
        Meters::new((self.frozen.value() - self.thawed.value()).max(0.0))
    }

    /// Whether it is frozen at the top.
    #[must_use]
    pub fn hard(&self) -> bool {
        self.frost().value() > 0.0 && self.thawed.value() <= 0.0
    }

    /// The share of the ground from the top to `depth` that is frozen.
    #[must_use]
    pub fn share(&self, depth: Meters) -> f64 {
        let d = depth.value().max(1e-3);
        ((d.min(self.frozen.value()) - self.thawed.value()) / d).clamp(0.0, 1.0)
    }

    /// `kind`'s parameters in this state for work that reaches `depth` into it: its sinkage as [`Self::law`] has it on top, its cohesion and
    /// friction by its water, and its cohesion with the frost's over the share of that depth it holds.
    #[must_use]
    pub fn soil(&self, kind: SoilKind, depth: Meters) -> SoilParams {
        let own = kind.params();
        let (cohesion, friction) = wet_strength(kind, self.saturation);
        let held = match kind {
            SoilKind::Sand | SoilKind::Gravel => damp_hold(self.saturation, friction),
            _ => Pascals::new(0.0),
        };
        let share = self.share(depth);
        let frost = if share > 0.0 { self.cemented(kind, friction).value() * share } else { 0.0 };
        SoilParams {
            sinkage: self.law(kind, self.hard()),
            cohesion: Pascals::new(cohesion.value() + held.value() + frost),
            friction,
            adhesion: adhesion(kind, self.saturation) * (1.0 - share),
            steel_friction: own.steel_friction.min(friction),
            ..*own
        }
    }

    /// `kind`'s sinkage law in this state, where it is `frozen` or where it is not: frost stiffens it as it strengthens it, all of that from 15 cm of
    /// it on.
    #[must_use]
    pub fn law(&self, kind: SoilKind, frozen: bool) -> Bekker {
        let law = wetted(kind, self.saturation);
        if !frozen {
            return law;
        }
        let (cohesion, friction) = wet_strength(kind, self.saturation);
        let thick = (self.frost().value() / BEARS).min(1.0);
        let bare = cohesion.value().max(1_000.0);
        let more = (1.0 + self.cemented(kind, friction).value() * thick / bare).min(STIFFEST);
        Bekker { k_c: law.k_c * more, k_phi: law.k_phi * more, ..law }
    }

    fn cemented(&self, kind: SoilKind, friction: Radians) -> Pascals {
        frozen_cohesion(kind, self.saturation, self.chill, friction)
    }
}
