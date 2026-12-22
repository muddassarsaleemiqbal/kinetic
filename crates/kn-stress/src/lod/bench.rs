//! A level-of-detail scene measured: its frame times against its budget, and its hashes on one thread and ten.

use super::{LodKind, TownReading};
use crate::save::Whole;

/// One run of a scene.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LodMeasure {
    /// Reducing and waking, on average, ms a frame.
    pub lod: f64,
    /// The whole simulation's average and worst frames, ms.
    pub average: f64,
    /// See `average`.
    pub worst: f64,
    /// The worst frame a strike woke a street in, ms.
    pub waking: f64,
    /// What happened by the end.
    pub reading: TownReading,
    /// The buses' nodes, and those the reductions take out.
    pub size: (usize, usize),
    /// Solves that failed, solves that did not settle, and the largest conservation error at the last commit.
    pub faults: (u32, u32, f64),
    /// The scene's hash at the end.
    pub hash: u64,
}

/// Runs `kind` at `scale` for `warm` frames, then measures `frames`; `None` if it cannot be built.
#[must_use]
pub fn measure(kind: LodKind, scale: u32, warm: u32, frames: u32) -> Option<LodMeasure> {
    let mut town = kind.build(scale)?;
    for _ in 0..warm {
        town.frame();
    }
    let mut out = LodMeasure { size: town.size(), ..LodMeasure::default() };
    for _ in 0..frames {
        let woken = town.reading().woken;
        let (mut lod, mut total) = (0.0, 0.0);
        for _ in 0..4 {
            town.step();
            let r = town.reading();
            lod += r.lod * 1e3;
            total += r.total * 1e3;
        }
        out.lod += lod;
        out.average += total;
        out.worst = out.worst.max(total);
        if town.reading().woken > woken {
            out.waking = out.waking.max(total);
        }
    }
    let n = f64::from(frames.max(1));
    (out.lod, out.average) = (out.lod / n, out.average / n);
    (out.reading, out.faults, out.hash) = (town.reading(), town.faults(), town.hash());
    Some(out)
}

/// The scene's hash after `frames` frames on one thread and on ten.
#[must_use]
pub fn determinism(kind: LodKind, scale: u32, frames: u32) -> [Option<u64>; 2] {
    [1, 10].map(|threads| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()?;
        pool.install(|| {
            let mut town = kind.build(scale)?;
            for _ in 0..frames {
                town.frame();
            }
            Some(town.hash())
        })
    })
}
