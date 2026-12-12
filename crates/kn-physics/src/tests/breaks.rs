//! Welds break one at a time, the worst first (`docs/research/prevalidate-damage-wear.md` §3.2).

use kn_math::DVec3;
use kn_units::Meters;

use crate::{BodyDesc, JointDesc, JointKind, Material, Member, Pose, Section, Settings, Shape, World};

/// A chain of 10 steel bars (0.2 m long, 50 mm square) welded end to end from a wall, each weld 30 mm square, in no
/// gravity, its tip pushed sideways for one step with 1.4 kN, about 1.5 times its root weld's ultimate moment
/// (`M = σ_u b³ / 6`, 1.8 kN·m at 400 MPa, over 2 m). Its welds break one at a time, the worst first, then the loads are
/// solved again: one real break leaves the rest of the chain free, its welds unloaded. Breaking every weld past
/// ultimate at once kept the load on welds whose load path the first break had cut: in the pre-validation's spike, at
/// 1.5 times, 4 welds and 5 bodies (decisions §20's 1,005 welds into 857 pieces).
#[test]
fn one_real_break_breaks_one_weld() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let wall = Shape::cuboid(DVec3::splat(0.4));
    let wall = w.add_body(&BodyDesc::fixed(wall, Material::CONCRETE, Pose::at(DVec3::new(-0.2, 2.0, 0.0)))).unwrap();
    let (n, l, b, weld) = (10_u32, 0.2, 0.05, 0.03);
    let member = Member {
        section: Section::Rectangle { y: Meters::new(weld), z: Meters::new(weld) },
        material: Material::STEEL,
    };
    let mut prev = wall;
    let mut prev_end = DVec3::new(0.2, 0.0, 0.0);
    let mut joints = Vec::new();
    for k in 0..n {
        let centre = DVec3::new(l * (f64::from(k) + 0.5), 2.0, 0.0);
        let bar = w
            .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::new(l, b, b)), Material::STEEL, Pose::at(centre)))
            .unwrap();
        let desc =
            JointDesc::new(JointKind::Fixed, prev_end, DVec3::new(-l / 2.0, 0.0, 0.0), DVec3::X).with_member(member);
        joints.push(w.add_joint(prev, bar, &desc).unwrap());
        prev = bar;
        prev_end = DVec3::new(l / 2.0, 0.0, 0.0);
    }
    let tip = prev;
    let at = w.pose(tip).unwrap().position + DVec3::X * (l / 2.0);
    w.apply_force(tip, DVec3::Y * 1400.0, at);
    w.step();
    let first = joints.iter().filter(|&&j| w.is_broken(j)).count();
    for _ in 0..60 {
        w.step();
    }
    let all = joints.iter().filter(|&&j| w.is_broken(j)).count();
    assert_eq!((first, all), (1, 1), "{first} welds broke at the push, {all} in all");
}

/// A 30 mm square steel weld.
fn weld_member() -> Member {
    Member { section: Section::Rectangle { y: Meters::new(0.03), z: Meters::new(0.03) }, material: Material::STEEL }
}

/// Three steel bars (0.2 m long, 50 mm square) welded end to end in free flight, in no gravity, added in `order`
/// (indices into left, middle, right: the first added is the tree's root). Returns the world, the bars left to right
/// and the two welds (left, right).
fn free_chain(order: [usize; 3]) -> (World, [crate::BodyId; 3], [crate::JointId; 2]) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let mut bars = [None; 3];
    for i in order {
        let centre = DVec3::new(0.2 * (f64::from(u32::try_from(i).unwrap()) - 1.0), 2.0, 0.0);
        let shape = Shape::cuboid(DVec3::new(0.2, 0.05, 0.05));
        bars[i] = Some(w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(centre))).unwrap());
    }
    let bars = bars.map(Option::unwrap);
    let weld = |w: &mut World, a: usize, b: usize| {
        let at = DVec3::new(0.2 * (f64::from(u32::try_from(a).unwrap()) - 0.5), 2.0, 0.0);
        let (pa, pb) = (w.pose(bars[a]).unwrap().position, w.pose(bars[b]).unwrap().position);
        let d = JointDesc::new(JointKind::Fixed, at - pa, at - pb, DVec3::X).with_member(weld_member());
        // Joined from the root's side, so each weld grafts its free bar.
        if order.iter().position(|&k| k == a) < order.iter().position(|&k| k == b) {
            w.add_joint(bars[a], bars[b], &d).unwrap()
        } else {
            w.add_joint(bars[b], bars[a], &d.reversed()).unwrap()
        }
    };
    let joints = if order[0] == 2 {
        let r = weld(&mut w, 1, 2);
        [weld(&mut w, 0, 1), r]
    } else {
        let l = weld(&mut w, 0, 1);
        [l, weld(&mut w, 1, 2)]
    };
    (w, bars, joints)
}

/// The free chain pushed sideways at its left tip for one step with 60 kN, enough to take both welds past ultimate
/// (the left one the worse: it carries two bars' inertia, the right one bar's). Event to event the left weld breaks,
/// the push no longer reaches the right bar, and the right weld holds: one break, whichever bar is the tree's root.
/// Breaking by the path to the root broke both when the middle bar was the root, the two welds then on sibling
/// branches (the round 12 review, finding 2).
#[test]
fn a_free_chain_breaks_one_weld_whatever_its_root() {
    let mut counts = Vec::new();
    for order in [[0, 1, 2], [1, 0, 2], [2, 1, 0]] {
        let (mut w, bars, joints) = free_chain(order);
        let at = w.pose(bars[0]).unwrap().position - DVec3::X * 0.1;
        w.step();
        w.apply_force(bars[0], DVec3::Y * 60_000.0, at);
        w.step();
        let first: Vec<bool> = joints.iter().map(|&j| w.is_broken(j)).collect();
        for _ in 0..60 {
            w.step();
        }
        let all = joints.iter().filter(|&&j| w.is_broken(j)).count();
        counts.push((order, first, all));
    }
    for (order, first, all) in &counts {
        assert_eq!((first.as_slice(), *all), (&[true, false][..], 1), "root order {order:?}: {counts:?}");
    }
}

/// A steel bar 1 m long, 50 mm square, hinged about z at one end to a fixed wall and welded at the other to a second
/// wall through a 30 mm weld, which closes a loop to that static wall; with `hanger`, a 0.5 m bar of the same section
/// hangs from its middle on a second weld. Returns the world, the beam, the hanger and the welds (the loop's first).
fn hinged_beam(w: &mut World, z: f64, hanger: bool) -> (crate::BodyId, Option<crate::BodyId>, Vec<crate::JointId>) {
    let wall = |w: &mut World, x: f64| {
        let shape = Shape::cuboid(DVec3::splat(0.2));
        w.add_body(&BodyDesc::fixed(shape, Material::CONCRETE, Pose::at(DVec3::new(x, 2.0, z)))).unwrap()
    };
    let (a, b) = (wall(w, -0.6), wall(w, 0.6));
    let shape = Shape::cuboid(DVec3::new(1.0, 0.05, 0.05));
    let beam = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.0, 2.0, z)))).unwrap();
    let hinge = super::joint_here(w, JointKind::Hinge { limits: None }, a, beam, DVec3::new(-0.5, 2.0, z), DVec3::Z);
    w.add_joint(a, beam, &hinge).unwrap();
    let end = super::joint_here(w, JointKind::Fixed, b, beam, DVec3::new(0.5, 2.0, z), DVec3::X);
    let mut welds = vec![w.add_joint(b, beam, &end.with_member(weld_member())).unwrap()];
    assert!(w.is_loop(welds[0]));
    let hung = hanger.then(|| {
        let shape = Shape::cuboid(DVec3::new(0.05, 0.5, 0.05));
        let at = Pose::at(DVec3::new(0.0, 1.725, z));
        let bar = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, at)).unwrap();
        let d = super::joint_here(w, JointKind::Fixed, beam, bar, DVec3::new(0.0, 1.975, z), DVec3::Y);
        welds.push(w.add_joint(beam, bar, &d.with_member(weld_member())).unwrap());
        bar
    });
    (beam, hung, welds)
}

/// A hinged beam welded to a wall at its other end, a bar hanging from its middle on a second weld, the bar's foot
/// pushed along the beam for one step with 30 kN: both welds pass ultimate. Event to event one breaks, the worse,
/// and the loads are solved again. A loop weld to a static body was keyed to no tree (`usize::MAX`), so its own
/// structure's cut did not hold it back, and both broke at once (the round 12 review, finding 3).
#[test]
fn a_structure_loses_one_weld_a_step() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let (_, hung, welds) = hinged_beam(&mut w, 0.0, true);
    let bar = hung.unwrap();
    w.step();
    let foot = w.pose(bar).unwrap().position - DVec3::Y * 0.25;
    w.apply_force(bar, DVec3::X * 30_000.0, foot);
    w.step();
    let broken = welds.iter().filter(|&&j| w.is_broken(j)).count();
    assert_eq!(broken, 1, "{:?}", welds.iter().map(|&j| w.joint_stress(j).map(|s| s.utilisation)).collect::<Vec<_>>());
}

/// Two hinged beams, apart, each welded to its own wall, both pushed past ultimate: each loses its weld in the same
/// step. Every loop weld to a static body shared one key, so only one broke a step, world-wide (the round 12 review,
/// finding 3).
#[test]
fn separate_structures_break_side_by_side() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let beams = [hinged_beam(&mut w, 0.0, false), hinged_beam(&mut w, 3.0, false)];
    w.step();
    for (beam, _, _) in &beams {
        w.apply_force(*beam, DVec3::Y * -30_000.0, w.pose(*beam).unwrap().position);
    }
    w.step();
    let broken: Vec<bool> = beams.iter().map(|(_, _, j)| w.is_broken(j[0])).collect();
    assert_eq!(broken, [true, true]);
}

/// Twelve bars welded on separate branches of a beam welded rigidly to a wall, all pushed past ultimate for two steps:
/// apart, each could break in the first, but at most `BREAKS_A_STEP` (8) do, the worst first, and the other four in
/// the next.
#[test]
fn breaks_a_step_are_capped() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let wall = Shape::cuboid(DVec3::splat(0.4));
    let wall = w.add_body(&BodyDesc::fixed(wall, Material::CONCRETE, Pose::at(DVec3::new(-0.2, 2.0, 0.0)))).unwrap();
    let shape = Shape::cuboid(DVec3::new(2.6, 0.1, 0.1));
    let beam = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(1.3, 2.0, 0.0)))).unwrap();
    let d = JointDesc::new(JointKind::Fixed, DVec3::X * 0.2, DVec3::X * -1.3, DVec3::X);
    w.add_joint(wall, beam, &d).unwrap();
    let mut bars = Vec::new();
    for k in 0..12_u32 {
        let x = 0.2 * f64::from(k) + 0.1;
        let shape = Shape::cuboid(DVec3::new(0.05, 0.3, 0.05));
        let bar = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(x, 2.2, 0.0)))).unwrap();
        let d = super::joint_here(&w, JointKind::Fixed, beam, bar, DVec3::new(x, 2.05, 0.0), DVec3::Y);
        bars.push((bar, w.add_joint(beam, bar, &d.with_member(weld_member())).unwrap()));
    }
    w.step();
    let push = |w: &mut World| {
        for (k, &(bar, _)) in (0..12_u32).zip(&bars) {
            let top = w.pose(bar).unwrap().position + DVec3::Y * 0.15;
            w.apply_force(bar, DVec3::Z * (20_000.0 + 100.0 * f64::from(k)), top);
        }
        w.step();
    };
    push(&mut w);
    let first = bars.iter().filter(|&&(_, j)| w.is_broken(j)).count();
    push(&mut w);
    let second = bars.iter().filter(|&&(_, j)| w.is_broken(j)).count();
    assert_eq!((first, second), (crate::world::BREAKS_A_STEP, 12));
}
