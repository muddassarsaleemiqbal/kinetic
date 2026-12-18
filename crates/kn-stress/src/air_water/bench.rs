//! An air-and-water scene measured: its frame times by side against its budget, what the boats did, and its hashes on
//! one thread and ten (`air-water.md` §5.2, §6).

use kn_math::DVec3;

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
    /// The sea's significant wave height, m.
    pub height: f64,
    /// The boats' mean speed ahead at the end, m/s.
    pub speed: f64,
    /// The water in the flooding boats at the end, m³.
    pub flooded: f64,
    /// The boats whose deck is below the mean sea at the end.
    pub awash: usize,
    /// The scene's hash at the end.
    pub hash: u64,
}

/// Runs `kind` at `scale` for `warm` frames, then measures `frames` frames; `None` for a scene not built yet.
#[must_use]
pub fn measure(kind: AirWaterKind, scale: u32, warm: u32, frames: u32) -> Option<AirWaterMeasure> {
    let mut fleet = kind.build(scale)?;
    let mut out = AirWaterMeasure { frames, height: fleet.significant_height().value(), ..AirWaterMeasure::default() };
    for _ in 0..warm {
        let _ = fleet.frame();
    }
    let (mut water, mut physics) = (0.0, 0.0);
    for _ in 0..frames {
        let s = fleet.frame();
        water += s.water;
        physics += s.physics;
        out.worst = out.worst.max(s.water);
        out.total_worst = out.total_worst.max(s.water + s.physics);
    }
    let n = f64::from(frames.max(1));
    (out.average, out.physics) = (water / n, physics / n);
    let world = fleet.world();
    let mut speeds = 0.0;
    for boat in fleet.boats() {
        let (Some(pose), Some((v, _))) = (world.pose(boat.body()), world.velocity(boat.body())) else { continue };
        speeds += v.dot(pose.rotation * DVec3::X);
        out.flooded += boat.flooded();
        let deck = pose.position.y + 0.5 * boat.class.size().y;
        if deck < 0.0 {
            out.awash += 1;
        }
    }
    let count = u32::try_from(fleet.boats().len()).unwrap_or(u32::MAX).max(1);
    out.speed = speeds / f64::from(count);
    out.hash = fleet.hash();
    Some(out)
}

/// The scene's hash after `frames` frames on one thread and on ten.
#[must_use]
pub fn determinism(kind: AirWaterKind, scale: u32, frames: u32) -> [Option<u64>; 2] {
    [1, 10].map(|threads| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()?;
        pool.install(|| {
            let mut fleet = kind.build(scale)?;
            for _ in 0..frames {
                let _ = fleet.frame();
            }
            Some(fleet.hash())
        })
    })
}
