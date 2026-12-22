//! L3 measured: its frames against its budget.

use super::{Yard, YardReading, YardSize};

/// One run of the scene.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct YardMeasure {
    /// Ranking the machines, and locking joints and letting them go, on average, ms a frame.
    pub lod: f64,
    /// The whole simulation's average and worst frames, ms.
    pub average: f64,
    /// See `average`.
    pub worst: f64,
    /// The worst frame a gauge went on in, ms.
    pub gauging: f64,
    /// The most joints locked at once.
    pub locked: usize,
    /// How it stands at the end.
    pub reading: YardReading,
    /// Faults, solves that failed and solves that did not settle, over the measured frames.
    pub faults: (u64, u32, u32),
    /// Whether every tick of soil is accounted for at the end.
    pub balanced: bool,
    /// The scene's hash at the end.
    pub hash: u64,
}

impl Yard {
    /// L3 at scale `k`: `k` sites side by side; `None` if it cannot be built.
    #[must_use]
    pub fn whole(k: u32) -> Option<Self> {
        Self::new(YardSize::site(k.max(1)))
    }
}

/// Runs L3 at scale `k` for `warm` frames, then measures `frames`; `None` if it cannot be built.
#[must_use]
pub fn measure(k: u32, warm: u32, frames: u32) -> Option<YardMeasure> {
    let mut yard = Yard::whole(k)?;
    for _ in 0..warm {
        let _ = yard.frame();
    }
    let (mut out, before) = (YardMeasure::default(), yard.faults());
    for _ in 0..frames {
        let gauges = yard.reading().attached;
        let (lod, ms) = yard.frame();
        out.lod += lod;
        out.average += ms;
        out.worst = out.worst.max(ms);
        out.locked = out.locked.max(yard.reading().locked.0);
        if yard.reading().attached > gauges {
            out.gauging = out.gauging.max(ms);
        }
    }
    let n = f64::from(frames.max(1));
    (out.lod, out.average) = (out.lod / n, out.average / n);
    let after = yard.faults();
    out.faults = (after.0 - before.0, after.1 - before.1, after.2 - before.2);
    out.balanced = yard.works().balanced();
    (out.reading, out.hash) = (yard.reading().clone(), yard.hash());
    Some(out)
}
