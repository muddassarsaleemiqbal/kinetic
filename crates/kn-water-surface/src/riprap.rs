//! Stone laid round a bridge's pier, so that a flood digs its bed away somewhere else (`air-water-hydro.md` §2.5).
//!
//! The hole at a pier ([`crate::scour`]) is what takes bridges down, and the common cure is an apron of rock on the bed round the pier.
//! The US highway authority's own rule for it is Design Guideline 11 of HEC-23 (P. F. Lagasse and others, *Bridge Scour and Stream
//! Instability Countermeasures*, 3rd ed., 2009, out of NCHRP Report 593), and what follows is that rule.
//!
//! - **How big the stone has to be** is Isbash's 1936 form, `d50 = 0.692 (K₁ K₂ V)² / ((S − 1) 2 g)`, for the river's mean speed `V` and
//!   stone of specific gravity `S`, 2.65. `K₁` is 1.5 at a round nose and 1.7 at a square one; `K₂` is 0.9 for a pier near the bank of a
//!   straight reach, 1.0 for most work and 1.7 for one in the main current at a sharp bend. It asks for bigger stone than people expect:
//!   0.30 m of it for 2.5 m/s at a round nose, which is the 306 mm the authority's own tested apron was built of.
//! - **How far out and how thick:** two pier widths all round, wider where the flow comes askew at a long pier, as the hole itself widens
//!   ([`crate::scour::Stream::digs`]); at least three stones thick, and half as much again where it is tipped in under water; its top level
//!   with the bed, in a hole dug for it, never mounded on top. A filter under it stops the bed washing up through it, and stops two thirds
//!   of the way out from the pier.
//! - **How it fails** is in three published ways (Y. M. Chiew, *Journal of Hydraulic Engineering* 121(9), 1995): the stones go where they
//!   are too small for the water (shear); the sand under them washes up between them where there is no filter (winnowing); and the hole
//!   that moves out to the apron's own edge undercuts it, so its edge falls in and the stones slide down (edge failure). Which way it goes
//!   is the rule's; how fast is an estimate here, each way taking the apron apart over the time the bare hole would have taken to form.

use kn_math::det;
use kn_units::{Meters, Seconds};

use crate::scour::{Hole, Nose, Pier, Stream};

/// Stone's specific gravity, and Isbash's coefficient.
const HEAVY: f64 = 2.65;
const ISBASH: f64 = 0.692;
const G: f64 = 9.806_65;
/// How far out it reaches, in pier widths, and how many stones thick it is laid; and how much thicker under water.
const REACH: f64 = 2.0;
const THICK: f64 = 3.0;
const TIPPED: f64 = 1.5;
/// How much of itself an apron with no filter loses over the time the bare hole takes: an estimate.
const WINNOWS: f64 = 0.3;
/// The least time to take an apron apart over, s.
const LEAST: f64 = 60.0;

/// Where the pier stands in the river, which says how much quicker than the river's mean the water at it runs.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Place {
    /// Near the bank of a straight reach.
    Bank,
    /// Anywhere ordinary.
    #[default]
    Open,
    /// In the main current at a sharp bend.
    Bend,
}

impl Place {
    /// The rule's `K₂`.
    #[must_use]
    pub const fn quicker(self) -> f64 {
        match self {
            Self::Bank => 0.9,
            Self::Open => 1.0,
            Self::Bend => 1.7,
        }
    }
}

/// The stone the rule asks for at `pier` in `stream`, by its median size.
#[must_use]
pub fn stone(stream: &Stream, pier: &Pier, place: Place) -> Meters {
    let shape = match pier.nose {
        Nose::Square => 1.7,
        Nose::Round | Nose::Sharp => 1.5,
    };
    let speed = shape * place.quicker() * det::max(stream.speed.value(), 0.0);
    Meters::new(ISBASH * speed * speed / ((HEAVY - 1.0) * 2.0 * G))
}

/// How far out from `pier` the rule asks the apron to reach, wider where the flow comes askew at a long pier.
#[must_use]
pub fn reach(pier: &Pier) -> Meters {
    let wide = det::max(pier.wide.value(), 0.0);
    let (sin, cos) = det::sin_cos(pier.skew.value().abs());
    let long = det::min(pier.long.value() / det::max(wide, 1e-6), 12.0);
    Meters::new(REACH * wide * det::pow(cos + long * sin, 0.65))
}

/// An apron of stone round a pier.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Apron {
    /// Its stone's median size.
    pub stone: Meters,
    /// How far out from the pier it reaches.
    pub reach: Meters,
    /// How thick it lies.
    pub thick: Meters,
    /// Whether a filter lies under it.
    pub filter: bool,
    /// How much of it has gone, from 0 to 1.
    pub gone: f64,
}

impl Apron {
    /// The apron the rule asks for at `pier` in `stream`, `tipped` in under water or laid in the dry.
    #[must_use]
    pub fn asked(stream: &Stream, pier: &Pier, place: Place, tipped: bool) -> Self {
        let stone = stone(stream, pier, place);
        let thick = THICK * stone.value() * if tipped { TIPPED } else { 1.0 };
        Self { stone, reach: reach(pier), thick: Meters::new(thick), filter: true, gone: 0.0 }
    }

    /// How many times too small its stone is for the water: 1 or less where the rule is met.
    #[must_use]
    pub fn short(&self, stream: &Stream, pier: &Pier, place: Place) -> f64 {
        let asked = stone(stream, pier, place).value();
        asked / det::max(self.stone.value(), 1e-6)
    }

    /// `dt` of `stream` at `pier`, with the bed round the apron's edge fallen `around`: stone too small for the water goes, the bed washes
    /// up through an apron with no filter, and an edge the bed has fallen below falls in.
    pub fn step(&mut self, stream: &Stream, pier: &Pier, place: Place, around: Meters, dt: Seconds) {
        let whole = det::max(stream.takes(pier.wide).value(), LEAST);
        let sheared = det::max(self.short(stream, pier, place) - 1.0, 0.0);
        let winnowed = if self.filter { 0.0 } else { WINNOWS };
        let thick = det::max(self.thick.value(), 1e-6);
        let edged = det::max(around.value() / thick - 1.0, 0.0);
        self.gone = det::clamp(self.gone + (sheared + winnowed + edged) * dt.value() / whole, 0.0, 1.0);
    }

    /// Whether the bed round it has fallen below its own thickness, so that its edge is going.
    #[must_use]
    pub fn edged(&self, around: Meters) -> bool {
        around.value() > self.thick.value()
    }

    /// `dt` of `stream` at `pier` with the apron over the bed: a whole apron lets the river dig nothing at the pier, and one that has begun
    /// to go lets it dig at the share of its own pace that the apron has lost. That share is an estimate.
    pub fn lets(&self, hole: &mut Hole, stream: &Stream, pier: &Pier, dt: Seconds) {
        if self.gone <= 0.0 {
            return;
        }
        hole.step(stream, pier, Seconds::new(dt.value() * self.gone));
    }
}

#[cfg(test)]
mod tests;
