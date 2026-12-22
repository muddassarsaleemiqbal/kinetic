//! The teeth, cutting edge or point a tool meets the ground with, worn by the soil it cuts and pulling harder for it
//! (`damage-wear-wear-faults.md` §2.8).
//!
//! What the bank carried of the last cut, over the way the lip moved in the step, wears the edge by Rabinowicz's law
//! ([`Edge::cut`]) as the ground it is in is hard and sharp ([`grit`]); and the edge's radius, grown by what it has
//! lost, bears on the ground ahead over and above the wedge its face shears ([`kn_terrain_tool::tip`]). A blunt bucket
//! so asks more of its cylinders and rides up out of its cut, and a new tooth puts it back ([`Edge::renew`]).
//!
//! **Snapped off.** A tooth stands out from its adapter as a short cantilever of hard, brittle steel. Rock that strikes it across
//! its length bends it, and past `f_u W` at its root it goes ([`Tooth::breaks_at`]): some 230 kN on a 20 t excavator's, twice what
//! its cylinders push with on a good day, so that it takes a blow, or the whole machine's weight on one tooth. What strikes is
//! read from the world's contacts by the lip ([`Teeth::strike`]), evened over a sixtieth of a second: the boom and its oil give
//! (at some 10 Hz), and no blow on a tooth is sharper than they let it be. Where one is gone its adapter's blunt nose meets the
//! ground.

use kn_math::DVec3;
use kn_physics::{BodyId, World};
use kn_terrain_soil::SoilKind;
use kn_terrain_tool::{Cut, Tool};
use kn_units::{Meters, Newtons, Pascals, Seconds};
use kn_wear::Edge;

/// The most teeth a row keeps apart.
const ROW: usize = 8;
/// How long a blow is spread over, s, and how near its tooth a contact lies, m.
const GIVES: f64 = 1.0 / 60.0;
const NEAR: f64 = 0.25;
/// The radius of the nose an adapter shows with its tooth gone, m (an estimate of a 20 t excavator's).
const NOSE: Meters = Meters::new(0.04);

/// One tooth, a cantilever out from its adapter.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tooth {
    /// Its width along the lip and its thickness across it, at its root.
    pub root: [Meters; 2],
    /// How far its tip stands out from there.
    pub reach: Meters,
    /// What its steel breaks at.
    pub ultimate: Pascals,
}

impl Tooth {
    /// A 20 t excavator's, 70 × 50 mm at its adapter and 0.2 m long, of cast steel hardened to 500 HBW, which breaks at 1.6 GPa (sizes
    /// of its class; EN ISO 18265 for the strength).
    pub const TWENTY_TONNES: Self =
        Self { root: [Meters::new(0.07), Meters::new(0.05)], reach: Meters::new(0.2), ultimate: Pascals::new(1.6e9) };

    /// The push across its tip that snaps it, `f_u b t² / 6 L`.
    #[must_use]
    pub fn breaks_at(&self) -> Newtons {
        let [b, t] = self.root.map(|m| m.value());
        Newtons::new(self.ultimate.value() * b * t * t / (6.0 * self.reach.value().max(1e-3)))
    }
}

/// A lip's teeth, evenly along it, each with what it feels and whether it stands.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Row {
    tooth: Tooth,
    count: usize,
    felt: [f64; ROW],
    gone: [bool; ROW],
}

/// A tool's teeth or edge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Teeth {
    /// Its steel, and how far it has worn.
    pub edge: Edge,
    /// The width of ground its tips meet, all of them together: the teeth's, or the whole of a plain edge.
    pub across: Meters,
    /// The teeth one by one, where rock can snap them.
    #[serde(default)]
    row: Option<Row>,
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
        Self { edge, across, row: None }
    }

    /// The same as `count` teeth like `tooth`, eight at the most, evenly along the lip, that rock can snap off.
    #[must_use]
    pub fn that_snap(mut self, count: usize, tooth: Tooth) -> Self {
        self.row = Some(Row { tooth, count: count.min(ROW), felt: [0.0; ROW], gone: [false; ROW] });
        self
    }

    /// How many teeth are gone.
    #[must_use]
    pub fn gone(&self) -> usize {
        self.row.map_or(0, |r| r.gone.iter().filter(|&&g| g).count())
    }

    /// Fits new teeth in place of worn and lost ones.
    pub fn renew(&mut self) {
        self.edge.renew();
        if let Some(row) = &mut self.row {
            (row.felt, row.gone) = ([0.0; ROW], [false; ROW]);
        }
    }

    /// The share of its teeth that still stands.
    fn standing(&self) -> f64 {
        self.row.map_or(1.0, |r| {
            let [all, gone] = [r.count, self.gone()].map(|n| f64::from(u32::try_from(n).unwrap_or(0)));
            if all > 0.0 { 1.0 - gone / all } else { 1.0 }
        })
    }

    /// What has struck the teeth of the lip `ends` (world) on `body`, which points along `ahead`, in the step `world` has just
    /// taken: each one's push across its length. Gives how many snapped.
    pub(crate) fn strike(&mut self, world: &World, body: BodyId, ends: [DVec3; 2], ahead: DVec3) -> usize {
        let Some(row) = &mut self.row else { return 0 };
        let along = ends[1] - ends[0];
        let mut loads = Vec::new();
        let found = world.body_loads(body, &mut loads);
        let mut pushed = [DVec3::ZERO; ROW];
        let count = f64::from(u32::try_from(row.count).unwrap_or(0));
        for load in loads.iter().skip(found.joints).take(found.contacts) {
            let at = (load.at - ends[0]).dot(along) / along.length_squared().max(1e-12);
            let off = load.at - ends[0] - along * at.clamp(0.0, 1.0);
            if off.length() > NEAR {
                continue;
            }
            // The tooth whose stretch of the lip it is.
            let mut from = 0.0;
            for push in pushed.iter_mut().take(row.count) {
                from += 1.0 / count;
                if at.clamp(0.0, 1.0) <= from + 1e-9 {
                    *push += load.force - ahead * load.force.dot(ahead);
                    break;
                }
            }
        }
        let (share, most) = (-libm::expm1(-world.settings().step.value() / GIVES), row.tooth.breaks_at().value());
        let mut lost = 0;
        for ((felt, gone), push) in row.felt.iter_mut().zip(&mut row.gone).zip(pushed).take(row.count) {
            *felt += (push.length() - *felt) * share;
            if !*gone && *felt > most {
                (*gone, lost) = (true, lost + 1);
            }
        }
        lost
    }

    /// The step a lip in `kind` with `share` of it in the bank takes: worn by `carried`, what the bank held it with over the last step, along the way
    /// `tool` goes in `step`; gives `cut`, the wedge its face shears, with the ground its tips bear on now.
    pub(crate) fn bite(
        &mut self,
        (tool, kind, share): (&Tool, SoilKind, f64),
        carried: Newtons,
        step: Seconds,
        cut: Cut,
    ) -> Cut {
        self.edge.cut(carried, Meters::new(tool.speed.value() * step.value()), grit(kind));
        let (standing, across) = (self.standing(), self.across * share);
        let cut = cut.with_tip(tool, self.edge.tip(), across * standing);
        if standing < 1.0 { cut.with_tip(tool, NOSE, across * (1.0 - standing)) } else { cut }
    }
}
