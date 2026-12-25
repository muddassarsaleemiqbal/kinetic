//! A damage-and-wear scene measured: its frame times by side against its budget, what happened in it, and its hashes
//! on one thread and ten (`damage-wear.md` §5.2, §6).

use super::DamageKind;
use super::crew::Count;

/// One run of a damage scene.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DamageMeasure {
    /// Frames measured, after the warm-up.
    pub frames: u32,
    /// The damage and wear's average frame, ms.
    pub average: f64,
    /// Their worst frame, ms.
    pub worst: f64,
    /// The physics' average frame, ms.
    pub physics: f64,
    /// The networks' average frame, ms.
    pub networks: f64,
    /// The worst frame of both together, ms.
    pub total_worst: f64,
    /// What happened, at the end.
    pub count: Count,
    /// The scene's hash at the end.
    pub hash: u64,
}

/// Runs `kind` at `scale` for `warm` frames, then measures `frames` frames; `None` for a scene not built yet.
#[must_use]
pub fn measure(kind: DamageKind, scale: u32, warm: u32, frames: u32) -> Option<DamageMeasure> {
    let mut scene = kind.scene(scale)?;
    for _ in 0..warm {
        let _ = scene.frame();
    }
    let mut out = DamageMeasure { frames, ..DamageMeasure::default() };
    let (mut damage, mut physics, mut networks) = (0.0, 0.0, 0.0);
    for _ in 0..frames {
        let s = scene.frame();
        damage += s.damage;
        physics += s.physics;
        networks += s.networks;
        out.worst = out.worst.max(s.damage);
        out.total_worst = out.total_worst.max(s.damage + s.physics + s.networks);
    }
    let n = f64::from(frames.max(1));
    (out.average, out.physics, out.networks) = (damage / n, physics / n, networks / n);
    out.count = scene.count();
    out.hash = scene.hash();
    Some(out)
}

/// The scene's hash after `frames` frames on one thread and on ten.
#[must_use]
pub fn determinism(kind: DamageKind, scale: u32, frames: u32) -> [Option<u64>; 2] {
    [1, 10].map(|threads| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()?;
        pool.install(|| {
            let mut scene = kind.scene(scale)?;
            for _ in 0..frames {
                let _ = scene.frame();
            }
            Some(scene.hash())
        })
    })
}

/// Builds `kind` at `scale` and steps it for as long as `want` says, for the quality gate's long runs (row S3),
/// reading the whole frame as the budget does (the damage, the multibody solve and the networks); `None` for a
/// scene not built yet.
#[must_use]
pub fn soak(kind: DamageKind, scale: u32, want: &crate::soak::Soak) -> Option<crate::soak::Soaked> {
    let mut scene = kind.scene(scale)?;
    Some(crate::soak::soak(want, || {
        let s = scene.frame();
        crate::soak::Frame::plain(s.damage + s.physics + s.networks)
    }))
}
