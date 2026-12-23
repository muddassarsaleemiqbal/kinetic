//! A row of stumps beside the trench: an oak's, a spruce's and an oak's, felled long since, whose main roots run across where it is dug (`terrain.md` §3.9).

use kn_couple_terrain::{Root, Rooted};
use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Shape, World};
use kn_terrain_tool::RootWood;
use kn_tree::laterals;
use kn_units::{Meters, Newtons};

/// Where each stands along the trench, how wide its tree was at breast height, m, and its roots' wood.
const STANDS: [(f64, f64, RootWood); 3] =
    [(1.5, 0.25, RootWood::BROADLEAF), (10.0, 0.30, RootWood::CONIFER), (16.0, 0.25, RootWood::BROADLEAF)];
/// How far off the trench's middle, on the side its spoil is not, how high a stump is left, and how deep its tree rooted, m.
const OFF: f64 = -2.6;
const HIGH: f64 = 0.35;
const DEEP: f64 = 1.0;

/// The stumps, stood in `world`, and their roots.
pub(super) fn stand(world: &mut World) -> Rooted {
    let mut roots = Vec::new();
    for (seed, (x, wide, wood)) in (1u64..).zip(STANDS) {
        let foot = DVec3::new(x, 0.0, OFF);
        let stump = Shape::Cylinder { radius: Meters::new(0.6 * wide), half_length: Meters::new(0.5 * HIGH) };
        // A cylinder's axis is its `x`.
        let up = kn_math::DQuat::from_rotation_arc(DVec3::X, DVec3::Y);
        let at = Pose::new(foot + DVec3::Y * (0.5 * HIGH), up);
        let _ = world.add_body(&BodyDesc::fixed(stump, Material::WOOD, at));
        let [breast, deep] = [wide, DEEP].map(Meters::new);
        roots.extend(laterals(breast, deep, seed).into_iter().map(|r| Root {
            ends: r.ends.map(|p| p + foot),
            widths: [r.width, Meters::ZERO],
            wood,
            cut: [false; 2],
        }));
    }
    Rooted::new(roots)
}

/// What the roots have done to whoever digs, for a person reading the bench.
#[must_use]
pub fn told(roots: &Rooted) -> String {
    let (parted, most) = roots.parted();
    let most = Newtons::new(most).value() / 1e3;
    if parted == 0 {
        return "main roots cross the trench from the stumps beside it".to_owned();
    }
    format!("{parted} main roots torn through, the toughest held the bucket with {most:.0} kN")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The trench beside the first stump: a main root of its that crosses it stalls the bucket until it parts, at no more than the wood of so thick a root can
    /// hold, twice over; the soil balances and the bench goes on from its save bit for bit.
    #[test]
    fn a_trench_goes_through_the_roots_beside_it() {
        let mut site = super::super::stony::bench().0;
        let all = site.rooted().unwrap().roots().len();
        let mut frames = 0;
        while site.rooted().unwrap().parted().0 < 1 && frames < 60 * 60 {
            let _ = site.frame();
            frames += 1;
        }
        let roots = site.rooted().unwrap();
        println!(
            "after {frames} frames {}; {all} roots, now {}: {}",
            told(roots),
            roots.roots().len(),
            site.describe()[0]
        );
        let (parted, most) = roots.parted();
        let [strength, _] = RootWood::BROADLEAF.at(Meters::new(0.09));
        let bound = 2.0 * 0.25 * core::f64::consts::PI * 0.09 * 0.09 * strength.value();
        assert!(parted >= 1 && most > 3e3 && most < bound, "{parted} {most} {bound}");
        assert!(site.balanced() && site.world.faults() == 0);
        let mut twin = super::super::stony::bench().0;
        twin.load(&site.save().unwrap()).unwrap();
        for _ in 0..10 {
            let _ = (site.frame(), twin.frame());
        }
        assert_eq!(site.hash(), twin.hash());
    }
}
