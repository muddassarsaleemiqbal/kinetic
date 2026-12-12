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

/// A 5 mm square steel weld: 25 mm², about 10 kN at steel's ultimate strength.
fn thin_member() -> Member {
    Member { section: Section::Rectangle { y: Meters::new(0.005), z: Meters::new(0.005) }, material: Material::STEEL }
}

/// Four steel bars A, B, C, D (0.2 m long, 50 mm square) end to end in free flight, in no gravity, AB and CD welded
/// by 5 mm square members and BC by an unbreakable weld. `split`: A→B and D→C are made first, so B→C closes a loop
/// between two trees; else A→B→C→D is one tree. A is pulled away from the rest along the chain at 60 kN for one
/// step: by equal acceleration AB carries 45 kN and CD 15 kN, both past their ultimate. AB is the worst, and its cut
/// leaves B, C and D with no load at all, so it alone breaks, then and in the second after (round 13 review,
/// finding 2: with the loop, CD broke with it).
#[test]
fn a_loop_between_trees_is_one_load_path() {
    for (split, composites) in [(true, true), (true, false), (false, true), (false, false)] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        w.set_composites(composites);
        let (l, b) = (0.2, 0.05);
        let bar = |w: &mut World, k: f64| {
            let shape = Shape::cuboid(DVec3::new(l, b, b));
            w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(l * (k + 0.5), 2.0, 0.0))))
                .unwrap()
        };
        let [a, bb, c, d] = [bar(&mut w, 0.0), bar(&mut w, 1.0), bar(&mut w, 2.0), bar(&mut w, 3.0)];
        let weld = |w: &mut World, left, right, member: Option<Member>, flip: bool| {
            let (x, y) = (DVec3::X * (l / 2.0), DVec3::X * (-l / 2.0));
            let desc = if flip {
                JointDesc::new(JointKind::Fixed, y, x, DVec3::X)
            } else {
                JointDesc::new(JointKind::Fixed, x, y, DVec3::X)
            };
            let desc = if let Some(m) = member { desc.with_member(m) } else { desc };
            if flip { w.add_joint(right, left, &desc).unwrap() } else { w.add_joint(left, right, &desc).unwrap() }
        };
        let (ab, cd) = if split {
            let ab = weld(&mut w, a, bb, Some(thin_member()), false);
            let cd = weld(&mut w, c, d, Some(thin_member()), true);
            let bc = weld(&mut w, bb, c, None, false);
            assert!(w.is_loop(bc), "B→C should close a loop");
            (ab, cd)
        } else {
            let ab = weld(&mut w, a, bb, Some(thin_member()), false);
            weld(&mut w, bb, c, None, false);
            (ab, weld(&mut w, c, d, Some(thin_member()), false))
        };
        w.step();
        w.apply_force(a, DVec3::X * -60_000.0, w.pose(a).unwrap().position);
        w.step();
        let first = (w.is_broken(ab), w.is_broken(cd));
        for _ in 0..60 {
            w.step();
        }
        let later = (w.is_broken(ab), w.is_broken(cd));
        assert_eq!((first, later), ((true, false), (true, false)), "split {split}, composites {composites}");
    }
}

/// Nine steel bars (0.2 m long, 50 mm square), each welded end-on to its own wall by a 5 mm square member, apart from
/// one another, in no gravity, each pulled straight off its wall at 20 kN for exactly one step and then left alone.
/// All nine pass their ultimate in that step, on separate load paths; the cap breaks eight then, the worst first, and
/// the ninth, whose overload was as real, in the next step, though its load is gone by then (round 13 review,
/// finding 3: it read nothing the next step and held for ever).
#[test]
fn a_break_the_cap_defers_still_happens() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let mut bars = Vec::new();
    for k in 0..9_u32 {
        let z = f64::from(k);
        let wall = Shape::cuboid(DVec3::splat(0.4));
        let wall = w.add_body(&BodyDesc::fixed(wall, Material::CONCRETE, Pose::at(DVec3::new(-0.2, 2.0, z)))).unwrap();
        let shape = Shape::cuboid(DVec3::new(0.2, 0.05, 0.05));
        let bar = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.1, 2.0, z)))).unwrap();
        let d = JointDesc::new(JointKind::Fixed, DVec3::X * 0.2, DVec3::X * -0.1, DVec3::X).with_member(thin_member());
        bars.push((bar, w.add_joint(wall, bar, &d).unwrap()));
    }
    w.step();
    for &(bar, _) in &bars {
        w.apply_force(bar, DVec3::X * 20_000.0, w.pose(bar).unwrap().position);
    }
    w.step();
    let first = bars.iter().filter(|&&(_, j)| w.is_broken(j)).count();
    w.step();
    let second = bars.iter().filter(|&&(_, j)| w.is_broken(j)).count();
    for _ in 0..10 {
        w.step();
    }
    let later = bars.iter().filter(|&&(_, j)| w.is_broken(j)).count();
    assert_eq!((first, second, later), (crate::world::BREAKS_A_STEP, 9, 9));
}

/// Two steel rotors (0.1 m across, 0.2 m long) each hinged to its own post about x, geared 1:1 by a coupling, in no
/// gravity; the first rotor's bearing holds a 5 mm square member (round 13 review, finding 6). Driven at 5 N·m through
/// the first for a second, then in one step pushed sideways at 20 kN, past the bearing's ultimate: the bearing breaks
/// with the coupling carrying the drive. Left alone after, the second rotor, frictionless and coupled to nothing that
/// stands, coasts at the rate it was released at (to 1e-9), and the coupling puts no effort on it. Before the fix the
/// coupling's last impulse stayed with it and was held on the surviving shaft every step.
#[test]
fn a_broken_coupled_joint_drives_nothing() {
    use crate::{CouplingDesc, Drive};
    use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters};
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let rotor = |w: &mut World, z: f64, member: Option<Member>| {
        let at = DVec3::new(0.0, 2.0, z);
        let post = Shape::cuboid(DVec3::splat(0.1));
        let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(at - DVec3::X * 0.2))).unwrap();
        let shape = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(0.05) };
        let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at))).unwrap();
        let d = super::joint_here(w, JointKind::Hinge { limits: None }, post, body, at - DVec3::X * 0.1, DVec3::X);
        let d = if let Some(m) = member { d.with_member(m) } else { d };
        (body, w.add_joint(post, body, &d).unwrap())
    };
    let (first, a) = rotor(&mut w, 0.0, Some(thin_member()));
    let (second, b) = rotor(&mut w, 1.0, None);
    let gear = w.add_coupling(&CouplingDesc { terms: vec![(a, 1.0), (b, -1.0)] }).unwrap();
    let drive = |torque: f64| Drive::Torque {
        torque: NewtonMeters::new(torque),
        damping: NewtonMeterSecondsPerRadian::new(0.0),
    };
    for _ in 0..240 {
        w.set_joint_drive(a, drive(5.0));
        w.step();
    }
    w.set_joint_drive(a, drive(5.0));
    w.apply_force(first, DVec3::Y * 20_000.0, w.pose(first).unwrap().position);
    w.step();
    assert!(w.is_broken(a), "the bearing held");
    w.set_joint_drive(a, drive(0.0));
    w.step();
    let released = w.velocity(second).unwrap().1.x;
    for _ in 0..60 {
        w.step();
    }
    let now = w.velocity(second).unwrap().1.x;
    let effort = match w.coupling_effort(gear, b) {
        Some(crate::Effort::Torque(t)) => t.value(),
        other => panic!("{other:?}"),
    };
    assert!(released.abs() > 10.0, "the second rotor turns at only {released} rad/s");
    assert!((now - released).abs() < 1e-9 * released.abs(), "released at {released} rad/s, now {now}");
    assert!(effort.abs() < 1e-12, "the coupling still puts {effort} N·m on it");
}

/// Two steel rotors geared 1:1 as in `a_broken_coupled_joint_drives_nothing`, each bearing a 5 mm square member, and
/// a lug welded to the first by another: the first bearing broken, the coupling drives nothing and joins nothing.
/// Then for exactly one step the lug is pulled off the first rotor (its weld about 15 kN) and the second rotor
/// pushed sideways (its bearing 20 kN), both past ultimate, on what are now two separate load paths: both break.
/// With the dead coupling still joining the trees' paths, the lug's weld read as on the second bearing's path, was
/// neither broken nor deferred, read nothing the next step and held for ever (round 14 review, finding 3).
#[test]
fn a_broken_coupling_joins_no_load_paths() {
    use crate::CouplingDesc;
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let rotor = |w: &mut World, z: f64| {
        let at = DVec3::new(0.0, 2.0, z);
        let post = Shape::cuboid(DVec3::splat(0.1));
        let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(at - DVec3::X * 0.2))).unwrap();
        let shape = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(0.05) };
        let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at))).unwrap();
        let d = super::joint_here(w, JointKind::Hinge { limits: None }, post, body, at - DVec3::X * 0.1, DVec3::X);
        (body, w.add_joint(post, body, &d.with_member(thin_member())).unwrap())
    };
    let (first, a) = rotor(&mut w, 0.0);
    let (second, b) = rotor(&mut w, 1.0);
    let lug_at = DVec3::new(0.0, 2.0, -0.2);
    let shape = Shape::cuboid(DVec3::splat(0.05));
    let lug = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(lug_at))).unwrap();
    let d = super::joint_here(&w, JointKind::Fixed, first, lug, lug_at + DVec3::Z * 0.025, DVec3::Z);
    let weld = w.add_joint(first, lug, &d.with_member(thin_member())).unwrap();
    w.add_coupling(&CouplingDesc { terms: vec![(a, 1.0), (b, -1.0)] }).unwrap();
    w.step();
    w.apply_force(first, DVec3::Y * 20_000.0, w.pose(first).unwrap().position);
    w.step();
    assert_eq!((w.is_broken(a), w.is_broken(b), w.is_broken(weld)), (true, false, false));
    w.step();
    w.apply_force(lug, DVec3::Z * -20_000.0, w.pose(lug).unwrap().position);
    w.apply_force(second, DVec3::Y * 20_000.0, w.pose(second).unwrap().position);
    w.step();
    for _ in 0..10 {
        w.step();
    }
    assert_eq!((w.is_broken(b), w.is_broken(weld)), (true, true));
}
