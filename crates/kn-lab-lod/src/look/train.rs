//! The road train: every body of it at every tier, stakes along its road, and the player as a post while the camera is
//! somewhere else.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_physics::Shape;
use kn_shell::{Paint, Placed};
use kn_stress::lod::monster::{RoadTrain, TrainPart};

use super::{AMBER, BLUE, CYAN, Drawn, GREEN, GREY, Mark, RED, Tint, WHITE};

/// How far apart the stakes stand, m, and how many there are either way of the player.
const APART: f64 = 50.0;
const STAKES: i32 = 20;
/// How far beside the train's middle they stand, m.
const BESIDE: f64 = 3.0;

/// A box `x`, `y`, `z`, m.
const fn block(x: f64, y: f64, z: f64) -> Shape {
    Shape::Box { half_extents: DVec3::new(0.5 * x, 0.5 * y, 0.5 * z) }
}

/// The paint of `part` of a train at tier `tier`.
fn paint(part: &TrainPart, tier: usize, tint: Tint) -> Paint {
    match (tint, tier) {
        (Tint::State, _) if part.worst >= 0.5 => RED,
        (Tint::State, _) if part.worst >= 0.25 => AMBER,
        (Tint::State, _) if part.worst >= 0.1 => GREEN,
        (Tint::State, _) if part.worst > 0.0 => WHITE,
        (Tint::State, _) => GREY,
        (_, 0) => GREEN,
        (_, 1) => CYAN,
        (_, 2) => AMBER,
        (Tint::Tier, 3) => BLUE,
        _ => GREY,
    }
}

/// Every mark of `train`, the player's while the camera does not ride with them.
pub(super) fn marks(train: &RoadTrain, tint: Tint, rides: bool) -> Vec<Drawn> {
    let tier = train.reading().tier;
    let part = |p: TrainPart| (Mark::Part(p.key), Placed::of(&p.pose), (p.shape, paint(&p, tier, tint)));
    let mut out: Vec<Drawn> = train.parts().into_iter().map(part).collect();
    let player = train.watcher();
    let nearest = (player / APART).floor().x;
    for i in -STAKES..=STAKES {
        let x = (nearest + f64::from(i)) * APART;
        let at = DVec3::new(x, 0.5, -BESIDE);
        out.push((Mark::Stake(x.to_bits()), Placed::at(at), (block(0.1, 1.0, 0.1), WHITE)));
    }
    if !rides {
        out.push((Mark::Player, Placed::at(player + DVec3::Y * 0.9), (block(0.5, 1.8, 0.5), AMBER)));
    }
    out
}
