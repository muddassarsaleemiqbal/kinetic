//! The town scenes, L1 and L4, measured: their frame times against their budgets. L2 has a bench of its own.

use super::{GridTown, LivingTown, Tiers};
use crate::save::Whole;

/// One run of a scene.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LodMeasure {
    /// What the level of detail does (choosing tiers, reducing, waking), on average, ms a frame.
    pub lod: f64,
    /// The whole simulation's average and worst frames, ms.
    pub average: f64,
    /// See `average`.
    pub worst: f64,
    /// The worst frame in which something came to a finer tier, ms.
    pub waking: f64,
    /// What must not have happened, each with how often it did.
    pub faults: Vec<(&'static str, u64)>,
    /// What went on, in words.
    pub notes: Vec<(String, String)>,
    /// The scene's hash at the end.
    pub hash: u64,
}

/// A scene this bench runs.
pub trait Scene: Whole {
    /// One 240 Hz step.
    fn step(&mut self);
    /// Seconds the last step took: what the level of detail did, and altogether.
    fn times(&mut self) -> (f64, f64);
    /// How many things have come to a finer tier so far.
    fn woken(&mut self) -> u32;
    /// What must not have happened, each with how often it did.
    fn faults(&self) -> Vec<(&'static str, u64)>;
    /// What went on in it, in words.
    fn notes(&mut self) -> Vec<(&'static str, String)>;
}

impl LivingTown {
    /// L1 at scale `k`; `None` if it cannot be built.
    #[must_use]
    pub fn whole(k: u32) -> Option<Self> {
        Self::new(k)
    }
}

impl Scene for LivingTown {
    fn step(&mut self) {
        self.step();
    }

    fn times(&mut self) -> (f64, f64) {
        (self.reading().lod, self.reading().total)
    }

    fn woken(&mut self) -> u32 {
        self.reading().finer.iter().sum()
    }

    fn faults(&self) -> Vec<(&'static str, u64)> {
        vec![("cars whose change or tyres failed", u64::try_from(self.faults()).unwrap_or(u64::MAX))]
    }

    fn notes(&mut self) -> Vec<(&'static str, String)> {
        Self::notes(self)
    }
}

impl GridTown {
    /// L4 at scale `k`; `None` if it cannot be built.
    #[must_use]
    pub fn whole(k: u32) -> Option<Self> {
        Self::new(k, 1, Tiers::Reduced)
    }
}

impl Scene for GridTown {
    fn step(&mut self) {
        self.step();
    }

    fn times(&mut self) -> (f64, f64) {
        (self.reading().lod, self.reading().total)
    }

    fn woken(&mut self) -> u32 {
        self.reading().woken
    }

    fn faults(&self) -> Vec<(&'static str, u64)> {
        let (failed, unsettled, _) = self.faults();
        vec![("failed solves", failed.into()), ("unsettled solves", unsettled.into())]
    }

    fn notes(&mut self) -> Vec<(&'static str, String)> {
        Self::notes(self)
    }
}

/// Runs `scene` for `warm` frames, then measures `frames`.
#[must_use]
pub fn measure(mut scene: impl Scene, warm: u32, frames: u32) -> LodMeasure {
    for _ in 0..warm {
        scene.frame();
    }
    let mut out = LodMeasure::default();
    for _ in 0..frames {
        let woken = scene.woken();
        let (mut lod, mut total) = (0.0, 0.0);
        for _ in 0..4 {
            scene.step();
            let t = scene.times();
            lod += t.0 * 1e3;
            total += t.1 * 1e3;
        }
        out.lod += lod;
        out.average += total;
        out.worst = out.worst.max(total);
        if scene.woken() > woken {
            out.waking = out.waking.max(total);
        }
    }
    let n = f64::from(frames.max(1));
    (out.lod, out.average) = (out.lod / n, out.average / n);
    let notes = scene.notes().into_iter().map(|(what, how)| (what.to_owned(), how));
    (out.faults, out.notes, out.hash) = (scene.faults(), notes.collect(), scene.hash());
    out
}

/// Steps `scene` for as long as `want` says, for the quality gate's long runs (row S3), reading the whole frame
/// as [`measure`] does: four steps, each timed whole.
#[must_use]
pub fn soak(mut scene: impl Scene, want: &crate::soak::Soak) -> crate::soak::Soaked {
    crate::soak::soak(want, || {
        let mut total = 0.0;
        for _ in 0..4 {
            scene.step();
            total += scene.times().1 * 1e3;
        }
        crate::soak::Frame::plain(total)
    })
}
