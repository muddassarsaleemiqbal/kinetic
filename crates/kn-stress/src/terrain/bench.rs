//! A terrain scene measured: its terrain-only frame times against its budget, the ledger checked every frame, and
//! its hashes on one thread and ten (`terrain.md` §7.2, the gate invariants).

use super::TerrainKind;

/// One run of a terrain scene.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TerrainMeasure {
    /// Frames measured, after the warm-up.
    pub frames: u32,
    /// The terrain's average and worst frame, ms.
    pub average: f64,
    /// The terrain's worst frame, ms.
    pub worst: f64,
    /// The multibody solve's average frame, ms.
    pub physics: f64,
    /// Frames after which the ledger did not balance.
    pub unbalanced: u32,
    /// The bank dug by the end, in ticks.
    pub dug: u64,
    /// The site's hash at the end.
    pub hash: u64,
}

/// Runs `kind` at `scale` for `warm` frames, then measures `frames` frames.
#[must_use]
pub fn measure(kind: TerrainKind, scale: u32, warm: u32, frames: u32) -> TerrainMeasure {
    let mut site = kind.build(scale);
    let mut out = TerrainMeasure { frames, ..TerrainMeasure::default() };
    for _ in 0..warm {
        let _ = site.frame();
        out.unbalanced += u32::from(!site.balanced());
    }
    let (mut sum, mut physics) = (0.0, 0.0);
    for _ in 0..frames {
        let s = site.frame();
        sum += s.terrain;
        physics += s.physics;
        out.worst = out.worst.max(s.terrain);
        out.unbalanced += u32::from(!site.balanced());
    }
    let n = f64::from(frames.max(1));
    out.average = sum / n;
    out.physics = physics / n;
    out.dug = site.dug();
    out.hash = site.hash();
    out
}

/// The site's hash after `frames` frames on one thread and on ten.
#[must_use]
pub fn determinism(kind: TerrainKind, scale: u32, frames: u32) -> [Option<u64>; 2] {
    [1, 10].map(|threads| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok()?;
        Some(pool.install(|| {
            let mut site = kind.build(scale);
            for _ in 0..frames {
                let _ = site.frame();
            }
            site.hash()
        }))
    })
}

/// Builds `kind` at `scale` and steps it for as long as `want` says, for the quality gate's long runs (row S3),
/// reading the whole frame (the multibody solve and every terrain phase) and whether the soil's books balanced
/// after it, which is row R5's soil part.
#[must_use]
pub fn soak(kind: TerrainKind, scale: u32, want: &crate::soak::Soak) -> crate::soak::Soaked {
    let mut site = kind.build(scale);
    crate::soak::soak(want, || {
        let s = site.frame();
        crate::soak::Frame::checked(s.physics + s.terrain, site.balanced())
    })
}
