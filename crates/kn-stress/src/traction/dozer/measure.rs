//! C2's budget (`tyres-tracks-rail.md` §6.2) for its dozers and their measurement: frames timed after a warm-up and
//! the state's hash on one thread and on the pool's.

use super::Scene;

/// C2's budget at 1×, ms a 60 fps frame of four steps: the traction's share (the tracks' rows and ruts) and the whole,
/// average and worst. The dozer is half of C2's machines; the excavator is not built yet.
pub const BUDGET: Budget = Budget { traction: (0.3, 0.8), total: (3.5, 6.5) };

/// A scene's budget, ms a frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Budget {
    /// Traction, average and worst.
    pub traction: (f64, f64),
    /// The whole simulation, average and worst.
    pub total: (f64, f64),
}

/// What a run measured, ms a frame: average and worst.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Measured {
    /// Traction: average and worst.
    pub traction: (f64, f64),
    /// The whole: average and worst.
    pub total: (f64, f64),
}

/// `k` dozers run `warm` frames, then `frames` timed. `None` if the scene cannot be built.
#[must_use]
pub fn measure(k: u32, warm: u32, frames: u32) -> Option<Measured> {
    let mut scene = Scene::new(k)?;
    for _ in 0..warm {
        let _ = scene.frame();
    }
    let mut m = Measured::default();
    for _ in 0..frames {
        let (total, traction) = scene.frame();
        m.traction = (m.traction.0 + traction, m.traction.1.max(traction));
        m.total = (m.total.0 + total, m.total.1.max(total));
    }
    let n = f64::from(frames.max(1));
    (m.traction.0, m.total.0) = (m.traction.0 / n, m.total.0 / n);
    Some(m)
}

/// The site's hash after `frames` frames of `k` dozers on the pool's threads, and on a pool of one thread.
#[must_use]
pub fn determinism(k: u32, frames: u32) -> (Option<u64>, Option<u64>) {
    let run = || {
        let mut scene = Scene::new(k)?;
        for _ in 0..frames {
            let _ = scene.frame();
        }
        Some(scene.site.hash())
    };
    let wide = run();
    let one = rayon::ThreadPoolBuilder::new().num_threads(1).build().ok().and_then(|pool| pool.install(run));
    (wide, one)
}
