//! Scene I: a 100,000-part vehicle (plan, section 17.1a). A road train of 72 wagons, 100,080 welded steel parts in
//! 360 rigid groups (`groups`, `train`), carrying scene E's hydraulics at 16 times (1,284 bodies, about 8,000 hose
//! segments) and scene C's harness at 2 times: 1,644 bodies, 31,299 nodes and 56,832 elements at scale 1. Every
//! step every group's tree welds' loads are recovered (their cost measured; they break nothing yet); at 2 s a part
//! is deleted (an edit), at 3 s a weld line breaks and a piece comes away, and each re-splits its group. The physics
//! core has no explicit mass properties or body removal yet, so a group's body keeps the mass it was built with when
//! a piece leaves it.

mod groups;
mod train;

use kn_math::DVec3;

use crate::composite::{Composite, Part};
use crate::scenes::{harness, hydraulics};
use crate::{DT_COUPLED, Stage};

/// Scene I at scale `k`: `k` times the wagons, hydraulics and harness.
#[must_use]
pub fn scene(k: u32, seed: u64) -> Composite {
    let mut stage = Stage::new(crate::scenes::machine::coupled_world(), DT_COUPLED);
    let mut parts: Vec<Box<dyn Part>> = Vec::new();
    if let Some(t) = train::Train::add(&mut stage, k, DVec3::new(0.0, 0.0, 60.0)) {
        parts.push(Box::new(t));
    }
    if let Some(rig) = hydraulics::build(&mut stage, DVec3::ZERO, 16 * k, seed) {
        parts.push(Box::new(rig));
    }
    parts.push(Box::new(harness::Harness::add(&mut stage, 2 * k, seed)));
    Composite::new(stage, parts, 4)
}
