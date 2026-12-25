//! Welds break one at a time, the worst first (`docs/research/prevalidate-damage-wear.md` §3.2).

use kn_math::{DQuat, DVec3};
use kn_units::{KilogramsPerCubicMeter, Meters};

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

/// A chain the stress gate's fuzzer drew (seed 100012; issue #43), its first five links, hung from a fixed block at
/// 240 Hz and one substep: a 4.4 kg plate on a free ball; welded to it through a 17 mm steel member, a 10.7 g plate; on
/// two sliders at their lower stops, a 0.13 kg capsule and a 0.43 kg box; on a free hinge, a 25 kg cylinder. The swing
/// loads the member past its ultimate strength and it breaks at step 78, leaving the light plate and the 25 kg
/// cylinder falling free. A chain swinging and falling under gravity gains no energy and nothing in it passes
/// 200 m/s. The stop impulse the capsule's slider took that step, held whole on the freed part, once threw it at
/// 837 m/s the step after (decisions §108).
#[test]
fn a_chain_freed_by_a_broken_weld_does_not_fly_apart() {
    let settings = Settings { step: kn_units::Seconds::new(1.0 / 240.0), substeps: 1, ..Settings::default() };
    let mut world = World::new(settings);
    let ground = Pose::at(DVec3::new(0.0, -0.5, 0.0));
    world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(200.0, 1.0, 200.0)), Material::CONCRETE, ground)).unwrap();
    let bodies = seed_100012_chain(&mut world);
    let g = 9.806_65;
    let mass = |b| crate::MassProperties::of(&world.shape(b).unwrap(), &world.material(b).unwrap()).mass.value();
    let masses: Vec<f64> = bodies.iter().map(|&b| mass(b)).collect();
    let energy = |world: &World| -> f64 {
        let pe: f64 = bodies.iter().zip(&masses).map(|(&b, m)| m * g * world.pose(b).unwrap().position.y).sum();
        world.kinetic_energy().value() + pe
    };
    let e0 = energy(&world);
    for n in 0..120 {
        world.step();
        let gained = energy(&world) - e0;
        for &b in &bodies {
            let (v, w) = world.velocity(b).unwrap();
            let r = world.shape(b).unwrap().local_half_extents().length();
            let speed = v.length() + w.length() * r;
            assert!(speed < 200.0, "step {n}: body {b:?} at {speed:.1} m/s");
        }
        assert!(gained < 1.0 && world.faults() == 0, "step {n}: gained {gained:.3e} J");
    }
}

/// Seed 100012's first five links as the fuzzer built them: each link's joint, its start, the direction it runs,
/// its shape, length and mass, hung from a fixed block at the first link's start.
fn seed_100012_chain(world: &mut World) -> Vec<crate::BodyId> {
    let links = seed_100012_links();
    let block = Shape::cuboid(DVec3::splat(0.1));
    let start = links[0].1;
    let mut prev = world.add_body(&BodyDesc::fixed(block, Material::STEEL, Pose::at(start))).unwrap();
    let mut bodies = Vec::new();
    for (desc, at, dir, shape, len, kg) in links {
        let density = kn_units::KilogramsPerCubicMeter::new(kg / shape.volume().value());
        let pose = Pose::new(at + dir * (len / 2.0), DQuat::from_rotation_arc(DVec3::X, dir));
        let link = world.add_body(&BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, pose)).unwrap();
        world.add_joint(prev, link, &desc).unwrap();
        bodies.push(link);
        prev = link;
    }
    bodies
}

/// A joint of seed 100012's chain: its kind, its parent's anchor and frame and its child's anchor, unsprung.
fn seed_joint(kind: JointKind, (anchor_parent, frame_parent): (DVec3, DQuat), anchor_child: DVec3) -> JointDesc {
    JointDesc {
        kind,
        anchor_parent,
        frame_parent,
        anchor_child,
        frame_child: DQuat::IDENTITY,
        compliance: crate::Compliance::default(),
        friction: crate::JointFriction::default(),
        member: None,
    }
}

/// Seed 100012's links: joint, start, direction, shape, length (m) and mass (kg).
fn seed_100012_links() -> [(JointDesc, DVec3, DVec3, Shape, f64, f64); 5] {
    let v = DVec3::new;
    let q = DQuat::from_xyzw;
    let joint = seed_joint;
    let slider = |hi: f64| JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(hi)]) };
    let sprung = seed_sprung_slider();
    let box_of = |x, y, z| Shape::Box { half_extents: v(x, y, z) };
    [
        (
            joint(
                JointKind::Ball,
                (DVec3::ZERO, q(0.0, -0.402_267_936_002_100_8, -0.398_284_247_887_021_16, 0.824_348_327_801_833_6)),
                v(-0.085_055_429_660_541_91, 0.0, 0.0),
            ),
            v(0.0, 3.302_360_507_451_171_5, 0.0),
            v(0.359_100_331_099_359_07, -0.656_649_907_470_953_9, 0.663_217_800_743_253_8),
            box_of(0.085_055_429_660_541_79, 0.149_786_645_263_184_7, 0.003_725_953_548_333_943),
            0.170_110_859_321_083_58,
            4.434_055_869_507_712,
        ),
        (
            seed_weld(),
            v(0.061_086_865_905_797_61, 3.190_657_227_418_177_5, 0.112_820_550_001_474_08),
            v(-0.998_775_058_896_762_1, 0.033_120_910_870_285_3, 0.036_761_215_824_451_916),
            box_of(0.280_944_178_403_919_66, 0.003_869_990_809_799_858, 0.052_457_659_582_632_81),
            0.561_888_356_807_839_3,
            0.010_658_175_094_865_755,
        ),
        (
            sprung,
            v(-0.500_113_210_758_357, 3.209_267_481_603_061, 0.133_476_249_155_333_7),
            v(-0.759_193_706_749_591_7, -0.645_506_490_778_472, -0.083_344_381_902_304_09),
            Shape::Capsule {
                half_length: Meters::new(0.008_772_155_817_840_825),
                radius: Meters::new(0.008_532_982_642_659_335),
            },
            0.034_610_276_921_000_32,
            0.128_647_093_692_482_45,
        ),
        (
            joint(
                slider(0.180_286_857_212_985_24),
                (
                    v(0.017_305_138_460_500_08, 0.0, 0.0),
                    q(
                        0.414_345_298_520_385_65,
                        -0.175_424_069_214_910_16,
                        0.161_503_625_647_459_85,
                        0.878_328_496_883_063,
                    ),
                ),
                v(-0.008_639_102_431_592_16, 0.0, 0.0),
            ),
            v(-0.526_389_115_185_641_1, 3.186_926_323_202_915, 0.130_591_677_017_885_35),
            v(-0.546_729_172_149_098_3, -0.771_883_310_038_447_3, 0.324_473_986_638_762_15),
            box_of(0.008_639_102_431_591_713, 0.091_954_944_893_001_7, 0.009_658_583_620_942_912),
            0.017_278_204_863_183_426,
            0.429_876_740_952_781_4,
        ),
        (
            joint(
                JointKind::Hinge { limits: None },
                (
                    v(0.008_639_102_431_591_716, 0.0, 0.0),
                    q(
                        -0.523_895_102_608_613,
                        0.250_335_718_015_155_25,
                        -0.136_332_667_781_155_83,
                        0.802_670_139_873_298_7,
                    ),
                ),
                v(-0.202_966_237_846_826_88, 0.0, 0.0),
            ),
            v(-0.535_835_613_826_712, 3.173_589_565_241_598, 0.136_198_005_031_803_74),
            v(-0.745_232_587_921_187_3, -0.638_267_967_905_082, -0.192_982_877_599_560_9),
            Shape::Cylinder {
                half_length: Meters::new(0.202_966_237_846_827_1),
                radius: Meters::new(0.114_427_262_021_787_6),
            },
            0.405_932_475_693_654_2,
            25.455_798_234_584_96,
        ),
    ]
}

/// Seed 100012's third joint: a slider with a spring and damper about its twist.
fn seed_sprung_slider() -> JointDesc {
    let (v, q) = (DVec3::new, DQuat::from_xyzw);
    let slider = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(0.160_627_884_572_614_54)]) };
    let mut sprung = seed_joint(
        slider,
        (
            v(0.280_944_178_403_919_66, 0.0, 0.0),
            q(-0.610_463_286_372_618_7, 0.260_685_060_254_709_67, -0.255_212_130_692_536_45, -0.703_025_350_679_843_4),
        ),
        v(-0.017_305_138_460_500_524, 0.0, 0.0),
    );
    sprung.compliance.angular_stiffness = kn_units::NewtonMetersPerRadian::new(30_030.364_052_035_577);
    sprung.compliance.angular_damping = kn_units::NewtonMeterSecondsPerRadian::new(0.076_724_281_546_584_8);
    sprung
}

/// Seed 100012's second joint: a weld through a 17 mm square steel member.
fn seed_weld() -> JointDesc {
    let side = Meters::new(0.017_440_139_848_551_84);
    let frame = DQuat::from_xyzw(
        0.564_989_751_812_161_5,
        -0.602_293_533_734_081_5,
        0.561_477_338_427_127_2,
        0.052_652_426_365_123_295,
    );
    JointDesc {
        member: Some(Member { section: Section::Rectangle { y: side, z: side }, material: Material::STEEL }),
        ..seed_joint(
            JointKind::Fixed,
            (DVec3::new(0.085_055_429_660_541_69, 0.0, 0.0), frame),
            DVec3::new(-0.280_944_178_403_919_7, 0.0, 0.0),
        )
    }
}

/// A concrete post of 10 × 10 mm under 100 kg is pressed with 9.8 MPa, a third of what crushes it (30) and three times what pulls it
/// apart (2.9): standing it bears that, and hung from a beam it lets go at once. Whichever body the joint was given first, and whichever way its `x` runs.
#[test]
fn a_concrete_post_bears_what_a_hanger_of_it_does_not() {
    for case in 0..8 {
        let [up, load_first, back] = [1, 2, 4].map(|bit| case & bit != 0);
        let mut w = World::new(Settings::default());
        let block = Shape::cuboid(DVec3::splat(0.2));
        let still = w.add_body(&BodyDesc::fixed(block, Material::STEEL, Pose::at(DVec3::Y * 2.0))).unwrap();
        let metal = Material { density: KilogramsPerCubicMeter::new(100.0 / 0.008), ..Material::STEEL };
        let side = if up { 1.0 } else { -1.0 };
        let at = Pose::at(DVec3::Y * (2.0 + side));
        let load = w.add_body(&BodyDesc::dynamic(block, metal, at)).unwrap();
        let side_of = |s: f64| DVec3::Y * (0.5 * side * s);
        let (first, second, way) = if load_first { (load, still, -1.0) } else { (still, load, 1.0) };
        let ten = Meters::new(0.01);
        let member = Member { section: Section::Rectangle { y: ten, z: ten }, material: Material::CONCRETE };
        let axis = DVec3::Y * if back { -side * way } else { side * way };
        let desc = JointDesc::new(JointKind::Fixed, side_of(way), side_of(-way), axis).with_member(member);
        let weld = w.add_joint(first, second, &desc).unwrap();
        for _ in 0..240 {
            w.step();
        }
        let hand = side * -100.0 * 9.806_65 / 1e-4;
        assert_eq!(w.is_broken(weld), !up, "{case}: {:?}", w.joint_stress(weld));
        if up {
            let axial = w.joint_stress(weld).unwrap().axial.value();
            assert!((axial / hand - 1.0).abs() < 1e-3, "{axial} Pa by {hand}");
        }
    }
}
