//! An air-and-water scene measured: its frame times by side against its budget, what the boats did, and its hashes on
//! one thread and ten (`air-water.md` §5.2, §6).

use super::AirWaterKind;

/// One run of an air-and-water scene.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AirWaterMeasure {
    /// Frames measured, after the warm-up.
    pub frames: u32,
    /// The water's average frame, ms.
    pub average: f64,
    /// The water's worst frame, ms.
    pub worst: f64,
    /// The physics' average frame, ms.
    pub physics: f64,
    /// The worst frame of both together, ms.
    pub total_worst: f64,
    /// The worst frame's re-split of welded parts after a break, ms.
    pub edit: f64,
    /// The sea's significant wave height, m.
    pub height: f64,
    /// The craft's mean speed ahead at the end, m/s.
    pub speed: f64,
    /// The water in the flooding craft at the end, m³.
    pub flooded: f64,
    /// The craft whose deck is below the mean sea at the end.
    pub awash: usize,
    /// The scene's hash at the end.
    pub hash: u64,
}

/// Runs `kind` at `scale` for `warm` frames, then measures `frames` frames; `None` for a scene not built yet.
#[must_use]
pub fn measure(kind: AirWaterKind, scale: u32, warm: u32, frames: u32) -> Option<AirWaterMeasure> {
    let mut scene = kind.build(scale)?;
    let mut out = AirWaterMeasure { frames, height: scene.significant_height().value(), ..AirWaterMeasure::default() };
    for _ in 0..warm {
        let s = scene.frame();
        out.edit = out.edit.max(s.edit);
    }
    let (mut water, mut physics) = (0.0, 0.0);
    for _ in 0..frames {
        let s = scene.frame();
        water += s.water;
        physics += s.physics;
        out.worst = out.worst.max(s.water);
        out.total_worst = out.total_worst.max(s.water + s.physics + s.edit);
        out.edit = out.edit.max(s.edit);
    }
    let n = f64::from(frames.max(1));
    (out.average, out.physics) = (water / n, physics / n);
    let tally = scene.tally();
    (out.speed, out.flooded, out.awash) = (tally.speed, tally.flooded, tally.awash);
    out.hash = scene.hash();
    Some(out)
}

/// The scene's hash after `frames` frames on one thread and on ten.
#[must_use]
pub fn determinism(kind: AirWaterKind, scale: u32, frames: u32) -> [Option<u64>; 2] {
    [1, 10].map(|threads| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()?;
        pool.install(|| {
            let mut scene = kind.build(scale)?;
            for _ in 0..frames {
                let _ = scene.frame();
            }
            Some(scene.hash())
        })
    })
}

/// Builds `kind` at `scale` and steps it for as long as `want` says, for the quality gate's long runs (row S3),
/// reading the whole frame as the budget does (the water, the multibody solve and the edits); `None` for a scene
/// not built yet.
#[must_use]
pub fn soak(kind: AirWaterKind, scale: u32, want: &crate::soak::Soak) -> Option<crate::soak::Soaked> {
    let mut scene = kind.build(scale)?;
    Some(crate::soak::soak(want, || {
        let s = scene.frame();
        crate::soak::Frame::plain(s.water + s.physics + s.edit)
    }))
}
