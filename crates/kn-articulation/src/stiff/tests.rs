//! The geometric stiffness's armature against a hand calculation.

use kn_body::{Pose, Sv};
use kn_math::DVec3;

use crate::{JointDesc, JointKind, JointPos, Link, LinkDynamics, Parent, Stage, Tree};

/// A chain hung from the world: links of `masses`, each a 0.26 m rod on a ball at its end (anchors ±0.13 m).
fn chain(masses: &[f64]) -> Tree {
    chain_from(masses, Parent::World(0))
}

/// The same chain, its first link's parent `root` (the world, or free).
fn chain_from(masses: &[f64], root: Parent) -> Tree {
    let links = masses
        .iter()
        .enumerate()
        .map(|(i, &m)| {
            let parent = if i == 0 { root } else { Parent::Link(i - 1) };
            let desc =
                JointDesc::new(JointKind::Ball, DVec3::new(0.13, 0.0, 0.0), DVec3::new(-0.13, 0.0, 0.0), DVec3::X);
            Link {
                body: i,
                parent,
                joint: Some((i, desc)),
                q: JointPos::Rot(kn_math::DQuat::IDENTITY),
                qd: DVec3::ZERO,
                pose: Pose::IDENTITY,
                mass: m,
                // A thin rod: m L² / 12 across, nothing about its axis.
                inertia: DVec3::new(0.0, 1.0, 1.0) * (m * 0.26 * 0.26 / 12.0),
                added: kn_body::Si::ZERO,
                damping: kn_body::Si::ZERO,
                force: DVec3::ZERO,
                torque: DVec3::ZERO,
                v: Sv::ZERO,
                dyn_: LinkDynamics::default(),
                rk: Stage::default(),
                riders: Vec::new(),
                slide: None,
            }
        })
        .collect();
    Tree { links, ..Tree::default() }
}

/// Two 1 g links carrying 100 t at 240 Hz (issue #42). The first link carries the second and the load, 100 000.001 kg,
/// at its child's joint 0.26 m away: `K = 100 000.001 kg × 9.806 65 m/s² × 0.26 m = 254 973 N·m/rad`, and
/// `h² K = 4.426 61 kg·m²` against its own inertia about its joint, `(2 × 1/12 + 2 × ¼) m L² / 3 = 2.253e-5 kg·m²`
/// (the mean of `m L² / 3` twice and nothing about the axis): an armature of `4.426 59 kg·m²`, to 1e-5. The load's own joint carries
/// nothing beyond it: no armature.
#[test]
fn a_light_link_under_a_heavy_load_gets_h_squared_k() {
    let mut t = chain(&[1e-3, 1e-3, 1e5]);
    let g = DVec3::new(0.0, -9.806_65, 0.0);
    let h = 1.0 / 240.0;
    t.set_stiffness_armature(g, h);
    let k = 100_000.001 * 9.806_65 * 0.26;
    let own = 1e-3 * 0.26 * 0.26 * (2.0 / 12.0 + 2.0 * 0.25) / 3.0;
    let first = t.links.first().map_or(f64::NAN, |l| l.dyn_.geometric);
    assert!((first - (h * h * k - own)).abs() < 1e-5, "first link's armature {first}");
    let last = t.links.last().map_or(f64::NAN, |l| l.dyn_.geometric);
    assert!(last == 0.0, "the load's armature {last}");
}

/// A chain of equal 1 kg links swings at `h ω ≪ 1`: `h² K = 2 × 9.81 × 0.26 / 57 600 = 8.9e-5 kg·m²` for the top
/// link, below its own `0.045 kg·m²`. Nothing is added, so no tree but a stiff one changes.
#[test]
fn a_chain_of_equal_links_is_untouched() {
    let mut t = chain(&[1.0, 1.0, 1.0]);
    t.set_stiffness_armature(DVec3::new(0.0, -9.806_65, 0.0), 1.0 / 240.0);
    assert!(t.links.iter().all(|l| l.dyn_.geometric == 0.0));
}

/// A free chain holds nothing up from its root: the heavier side of each joint may be what rests on the ground (#43).
/// Free, `[1 g, 1 g, 100 t]` from its 1 g end, its middle link is pulled by no more than the 1 g beyond its own joint:
/// `K = 1e-3 kg × 9.806 65 m/s² × 0.26 m = 2.55e-3 N·m/rad`, `h² K = 4.4e-8 kg·m²` below its own `2.253e-5 kg·m²`:
/// no armature, as the same chain gets rooted at its load (where its middle link carries the 1 g end). Hung from the
/// world by that end, its middle link carries the load: `4.426 59 kg·m²`, the test above.
#[test]
fn a_free_chain_is_pulled_by_its_lighter_side() {
    let g = DVec3::new(0.0, -9.806_65, 0.0);
    let h = 1.0 / 240.0;
    for masses in [[1e-3, 1e-3, 1e5], [1e5, 1e-3, 1e-3]] {
        let mut t = chain_from(&masses, Parent::Free);
        t.set_stiffness_armature(g, h);
        assert!(t.links.iter().all(|l| l.dyn_.geometric == 0.0), "{masses:?}: {:?}", geometric(&t));
    }
}

/// Free, `[100 t, 1 g, 100 t]`: its middle link is pulled by 100 t from either side, as hung from the world:
/// `h² K − I = 4.426 59 kg·m²`, to 1e-5.
#[test]
fn a_free_chain_pulled_from_both_sides_keeps_its_armature() {
    let mut t = chain_from(&[1e5, 1e-3, 1e5], Parent::Free);
    let h = 1.0 / 240.0;
    t.set_stiffness_armature(DVec3::new(0.0, -9.806_65, 0.0), h);
    let own = 1e-3 * 0.26 * 0.26 * (2.0 / 12.0 + 2.0 * 0.25) / 3.0;
    let middle = t.links.get(1).map_or(f64::NAN, |l| l.dyn_.geometric);
    assert!((middle - (h * h * 1e5 * 9.806_65 * 0.26 - own)).abs() < 1e-5, "middle link's armature {middle}");
}

fn geometric(t: &Tree) -> Vec<f64> {
    t.links.iter().map(|l| l.dyn_.geometric).collect()
}
