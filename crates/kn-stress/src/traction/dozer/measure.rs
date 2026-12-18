//! The dozer site's hash on one thread and on the pool's; C2's budget and timing are in [`crate::traction::c2`].

use super::Scene;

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
