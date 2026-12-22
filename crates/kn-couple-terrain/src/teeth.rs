//! The teeth, cutting edge or point a tool meets the ground with, worn by the soil it cuts and pulling harder for it
//! (`damage-wear-wear-faults.md` §2.8).
//!
//! What the bank carried of the last cut, over the way the lip moved in the step, wears the edge by Rabinowicz's law
//! ([`Edge::cut`]) as the ground it is in is hard and sharp ([`grit`]); and the edge's radius, grown by what it has
//! lost, bears on the ground ahead over and above the wedge its face shears ([`kn_terrain_tool::tip`]). A blunt bucket
//! so asks more of its cylinders and rides up out of its cut, and a new tooth puts it back ([`Edge::renew`]).

use kn_terrain_soil::SoilKind;
use kn_terrain_tool::{Cut, Tool};
use kn_units::{Meters, Newtons, Seconds};
use kn_wear::Edge;

/// A tool's teeth or edge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Teeth {
    /// Its steel, and how far it has worn.
    pub edge: Edge,
    /// The width of ground its tips meet, all of them together: the teeth's, or the whole of a plain edge.
    pub across: Meters,
}

/// How much of a soil wears steel as quartz does, 0 to 1: the share of its grains harder than the steel and large
/// enough to plough it. Gravel's 0.9 and loam's 0.15 are the design's (WR-09); the rest stand between them by their
/// sand, and are estimates: no measured abrasiveness of these eight kinds is in hand.
#[must_use]
pub const fn grit(kind: SoilKind) -> f64 {
    match kind {
        SoilKind::Gravel | SoilKind::CrushedRock => 0.9,
        SoilKind::Sand => 0.7,
        SoilKind::Loam => 0.15,
        SoilKind::Silt => 0.08,
        SoilKind::Clay => 0.05,
        SoilKind::Peat => 0.01,
        SoilKind::Snow => 0.0,
    }
}

impl Teeth {
    /// Teeth of `edge` meeting the ground over `across` in all.
    #[must_use]
    pub const fn new(edge: Edge, across: Meters) -> Self {
        Self { edge, across }
    }

    /// The step a lip in `kind` takes: worn by `carried`, what the bank held it with over the last step, along the way
    /// `tool` goes in `step`; gives `cut`, the wedge its face shears, with the ground its tips bear on now.
    pub(crate) fn bite(&mut self, (tool, kind): (&Tool, SoilKind), carried: Newtons, step: Seconds, cut: Cut) -> Cut {
        self.edge.cut(carried, Meters::new(tool.speed.value() * step.value()), grit(kind));
        cut.with_tip(tool, self.edge.tip(), self.across)
    }
}
