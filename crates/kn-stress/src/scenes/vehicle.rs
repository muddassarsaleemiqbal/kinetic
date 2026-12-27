//! Scene I: a 100,000-part vehicle (plan, section 17.1a). A road train of 72 wagons, 100,080 welded steel parts in
//! 360 rigid groups (`groups`, `train`), carrying scene E's hydraulics at 16 times (1,284 bodies, about 8,000 hose
//! segments) and scene C's harness at 2 times: 1,644 bodies, 31,299 nodes and 56,832 elements at scale 1. Each
//! awake group's welds' loads are solved as a frame from the loads on its body every fourth step and at once on a
//! sharp load (`kn_structure::SIXTY_HERTZ`; their cost measured; they break nothing yet); at 2 s a part is deleted
//! (an edit), at 3 s a weld line breaks and a piece comes away, and each re-splits its group, the body that lost
//! parts taking the rest's mass.

mod groups;
mod impact;
pub(crate) mod train;

#[cfg(test)]
mod tests;

use kn_math::DVec3;

use crate::Stage;
use crate::archipelago::Island;
use crate::composite::{Composite, Part};
use crate::implicit::scene::{FleetIsland, ImplicitIsland, ImplicitScene};
use crate::scenes::{harness, hydraulics};

/// Scene I at scale `k`: `k` such vehicles side by side, each its train, its hydraulics and its harness, on `kn-implicit` with P2's
/// linear and secant networks, stepped as whole-frame parallel islands. Nothing joins one vehicle to the next, nor a vehicle's three
/// parts: solved as one island of each sort, a scene of eight went eight times through more than a core's cache holds.
#[must_use]
pub fn scene(k: u32, seed: u64) -> ImplicitScene {
    let mut islands = Vec::new();
    for v in 0..k.max(1) {
        // Beside the one before: the trains' rows as `Train::lay_down` lays them, the rigs well clear of each other.
        let (row, beside, seed) =
            (DVec3::NEG_Z * (4.0 * f64::from(v)), DVec3::X * (50.0 * f64::from(v)), seed.wrapping_add(v.into()));
        if let Some(train) = ImplicitIsland::build_train(1, DVec3::new(0.0, 0.0, -10.0) + row, 1) {
            islands.push(FleetIsland::Implicit(Box::new(train)));
        }
        if let Some(rig) = ImplicitIsland::build_hydraulics(beside, 16, seed, 1) {
            islands.push(FleetIsland::Implicit(Box::new(rig)));
        }
        let mut stage = Stage::new(crate::scenes::machine::coupled_world());
        let harness = harness::Harness::add(&mut stage, 2, seed);
        harness.once_a_frame(&mut stage, true);
        islands.push(FleetIsland::Stage(Box::new(Island::new(stage, vec![Box::new(harness)]))));
    }
    ImplicitScene::new(islands, 4)
}

/// [`scene`] with its train laid `lift` metres higher: a rounding's lift (1e-16 m moves its wheels' centres by an ulp)
/// is the control a change's drift is measured against, the trajectory's own sensitivity (decisions §34). Stepped on
/// `kn-physics`'s `World`, its train on tyres (`train/shod.rs`, #107).
#[must_use]
pub fn scene_lifted(k: u32, seed: u64, lift: f64) -> Composite {
    let mut stage = Stage::new(crate::scenes::machine::coupled_world());
    let mut parts: Vec<Box<dyn Part>> = Vec::new();
    // The train stands beside the rigs, which run along +z from z = 4 m by 1.6 m a group (105 m at scale 1).
    if let Some(t) = train::Shod::add(&mut stage, k, DVec3::new(0.0, lift, -10.0)) {
        parts.push(Box::new(t));
    }
    if let Some(rig) = hydraulics::build(&mut stage, DVec3::ZERO, 16 * k, seed) {
        parts.push(Box::new(rig));
    }
    parts.push(Box::new(harness::Harness::add(&mut stage, 2 * k, seed)));
    Composite::new(stage, parts, 4)
}
