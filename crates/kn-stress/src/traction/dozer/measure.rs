//! The dozer site's hash on one thread and on ten; C2's budget and timing are in [`crate::traction::c2`].

use super::Scene;
use crate::save::agreement;

/// The site's hash after `frames` frames of `k` dozers on one thread and on ten.
#[must_use]
pub fn determinism(k: u32, frames: u32) -> [Option<u64>; 2] {
    agreement(|| Some(Scene::new(k)?.site), frames)
}
