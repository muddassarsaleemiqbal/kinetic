//! Bench 1's two cars side by side, the road going by under them: every body of each at its tier, a statistical one
//! as a box its size, stakes along the road, and the player as a post while they fly by themselves.

use kn_math::DVec3;
use kn_physics::{Pose, Shape};
use kn_shell::{Paint, Placed};
use kn_stress::lod::FarAndBack;

use super::{AMBER, BLUE, CYAN, Drawn, GREEN, GREY, Mark, Tint, WHITE};

/// How far either side of the middle the two are, m: the whole one behind, the one that changes in front.
const ASIDE: f64 = 2.0;
/// How far apart the stakes stand, m, how many there are either way, and how far behind the cars.
const APART: f64 = 10.0;
const STAKES: i32 = 20;
const BEHIND: f64 = 4.5;
/// The box a statistical car is drawn as, m.
const BOX: DVec3 = DVec3::new(5.0, 1.0, 1.8);

/// A box `size`, m.
fn block(size: DVec3) -> Shape {
    Shape::Box { half_extents: size * 0.5 }
}

/// The paint of a car at tier `tier`: by it, or by how often it is stepped, a statistical one ten times a second.
const fn paint(tier: usize, tint: Tint) -> Paint {
    match (tint, tier) {
        (Tint::State, _) => WHITE,
        (_, 0) => GREEN,
        (_, 1) => CYAN,
        (_, 2) => AMBER,
        (Tint::Tier, _) => BLUE,
        _ => GREY,
    }
}

/// Every mark of the two.
pub(super) fn marks(two: &FarAndBack, tint: Tint, rides: bool) -> Vec<Drawn> {
    let mut out = Vec::new();
    let tiers = two.cars().map_or([3; 2], |cars| cars.map(|c| c.tier));
    let drawn = two.drawn();
    let gone = drawn[0].1;
    for (i, ((bodies, run), tier)) in drawn.iter().zip(tiers).enumerate() {
        let at = DVec3::new(run - gone, 0.0, if i == 0 { -ASIDE } else { ASIDE });
        let paint = paint(tier, tint);
        if bodies.is_empty() {
            let place = Placed::at(at + DVec3::Y * (0.3 + 0.5 * BOX.y));
            out.push((Mark::Car(i, None), place, (block(BOX), paint)));
        }
        out.extend(bodies.iter().map(|&(body, shape, pose)| {
            let placed = Placed::of(&Pose::new(at + pose.position, pose.rotation));
            (Mark::Car(i, Some(body)), placed, (shape, paint))
        }));
    }
    let nearest = (DVec3::X * (gone / APART)).floor().x;
    for i in -STAKES..=STAKES {
        let x = (nearest + f64::from(i)) * APART;
        let at = DVec3::new(x - gone, 0.5, -BEHIND);
        out.push((Mark::Stake(x.to_bits()), Placed::at(at), (block(DVec3::new(0.1, 1.0, 0.1)), WHITE)));
    }
    if rides {
        let at = DVec3::new(0.0, 0.9, 2.0 * ASIDE + two.player().0);
        out.push((Mark::Player, Placed::at(at), (block(DVec3::new(0.5, 1.8, 0.5)), AMBER)));
    }
    out
}
