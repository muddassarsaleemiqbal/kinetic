//! L2 measured: its frames against its budget tier by tier, its worst frames where a tier changes and where the player
//! edits it.

use super::{Phase, Plan, RoadTrain, Size, TrainReading};
use crate::save::Whole;

/// The visit measured: from 4 km, ten seconds aboard (`lod.md` §5.1).
const PLAN: Plan = Plan { from: 4_000.0, stay: 10.0 };

/// One run of the scene.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TrainMeasure {
    /// Choosing and changing tiers, on average, ms a frame.
    pub lod: f64,
    /// The whole simulation's average and worst frames, ms.
    pub average: f64,
    /// See `average`.
    pub worst: f64,
    /// At LOD0 to LOD3: the frames spent, and their average and worst, ms.
    pub tiers: [(u32, f64, f64); 4],
    /// The worst frame that a tier changed in, and the worst within half a second of an edit, ms.
    pub changing: f64,
    /// See `changing`.
    pub editing: f64,
    /// What there is to see at the end, and the most kept of the vehicle while it was far, bytes.
    pub reading: TrainReading,
    /// See `reading`.
    pub kept: usize,
    /// The most welds broken in it, and the worst any weld was loaded, a share of steel's ultimate strength.
    pub broken: usize,
    /// See `broken`.
    pub weld: f64,
    /// What the slowest build took off the simulation's thread, s.
    pub slowest: f64,
    /// Solves that failed and that did not settle, and anything else that went wrong.
    pub faults: (u32, u32, u32),
    /// The scene's hash at the end.
    pub hash: u64,
}

impl RoadTrain {
    /// L2 at scale `k`; `None` if it cannot be built.
    #[must_use]
    pub fn whole(k: u32) -> Option<Self> {
        Self::new(k, Size::WHOLE, PLAN)
    }
}

/// Runs L2 at scale `k` for `warm` frames, then measures `frames`; `None` if it cannot be built.
#[must_use]
pub fn measure(k: u32, warm: u32, frames: u32) -> Option<TrainMeasure> {
    let mut scene = RoadTrain::whole(k)?;
    for _ in 0..warm {
        scene.frame();
    }
    let mut out = TrainMeasure::default();
    let (mut edited, mut faults) = (0, scene.faults());
    for _ in 0..frames {
        let before = scene.reading();
        scene.wait();
        scene.frame();
        let after = scene.reading();
        let (ms, lod) = (scene.times().total * 1e3, scene.times().lod * 1e3);
        out.average += ms;
        out.lod += lod;
        out.worst = out.worst.max(ms);
        if let Some((n, sum, worst)) = out.tiers.get_mut(before.tier) {
            (*n, *sum, *worst) = (*n + 1, *sum + ms, worst.max(ms));
        }
        if after.changes != before.changes {
            out.changing = out.changing.max(ms);
        }
        let aboard = matches!(after.phase, Phase::Aboard(_));
        edited = if aboard && (after.broken != before.broken || after.checks < before.checks) { 30 } else { edited };
        if edited > 0 {
            out.editing = out.editing.max(ms);
            edited -= 1;
        }
        out.kept = out.kept.max(after.kept);
        out.broken = out.broken.max(after.broken);
        out.weld = out.weld.max(after.worst);
        let now = scene.faults();
        out.faults.0 += now.0.saturating_sub(faults.0);
        out.faults.1 += now.1.saturating_sub(faults.1);
        faults = now;
    }
    let n = f64::from(frames.max(1));
    (out.average, out.lod) = (out.average / n, out.lod / n);
    for (n, sum, _) in &mut out.tiers {
        *sum /= f64::from((*n).max(1));
    }
    out.faults.2 = u32::from(scene.wrong().is_some());
    out.slowest = scene.slowest();
    (out.reading, out.hash) = (scene.reading(), scene.hash());
    Some(out)
}
