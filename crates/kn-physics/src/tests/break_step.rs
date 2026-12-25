//! A break's cost to whatever broke it, measured at two step rates (the quality gate's row R7).
//!
//! A weld is checked at the end of the step, and was removed for the next one (§105, §109), so whatever broke it was held
//! by it for the whole of the step it broke in: the ram below lost 2.3378 m/s at 240 Hz and 0.6814 at 960 (decision
//! §1451). The step is taken again without the weld now, which keeps its breaking energy (`world/struck.rs`, §1446).

use kn_math::DVec3;
use kn_units::{Meters, Seconds};

use crate::{BodyDesc, JointDesc, JointKind, Material, Member, Pose, Section, Settings, Shape, World};

/// The weld's side, m.
const SIDE: f64 = 0.02;

/// A 27 kg ram at 5 m/s, in no gravity, meeting the free end of a 0.1 m steel bar that a 20 mm square weld holds to a
/// wall, or nothing if not `welded`, stepped at `hertz` until it is through. Returns what speed the ram has lost, m/s, and
/// what energy the two have, J.
fn ram_through(hertz: f64, steps: usize, welded: bool) -> [f64; 2] {
    let mut w = World::new(Settings {
        gravity: DVec3::ZERO,
        step: Seconds::new(1.0 / hertz),
        substeps: 1,
        ..Settings::default()
    });
    let wall = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.4)), Material::CONCRETE, Pose::at(DVec3::ZERO));
    let wall = w.add_body(&wall).unwrap();
    let bar = Shape::cuboid(DVec3::new(0.1, 0.025, 0.025));
    let bar = w.add_body(&BodyDesc::dynamic(bar, Material::STEEL, Pose::at(DVec3::new(0.5, 0.0, 0.0)))).unwrap();
    let weld = welded.then(|| {
        let member = Member {
            section: Section::Rectangle { y: Meters::new(SIDE), z: Meters::new(SIDE) },
            material: Material::STEEL,
        };
        let weld = JointDesc::new(JointKind::Fixed, DVec3::new(0.4, 0.0, 0.0), DVec3::new(-0.1, 0.0, 0.0), DVec3::X);
        w.add_joint(wall, bar, &weld.with_member(member)).unwrap()
    });
    let start = Pose::at(DVec3::new(0.62, 0.3, 0.0));
    let ram = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.15)), Material::STEEL, start)).unwrap();
    w.launch(ram, start, (DVec3::new(0.0, -5.0, 0.0), DVec3::ZERO), &[]).unwrap();
    let energy = |w: &World| w.trees.iter().map(kn_articulation::Tree::kinetic_energy).sum::<f64>();
    let before = energy(&w);
    for _ in 0..steps {
        w.step();
    }
    assert!(weld.is_none_or(|weld| w.is_broken(weld)), "the weld still holds at {hertz} Hz");
    [5.0 - w.velocity(ram).unwrap().0.length(), before - energy(&w)]
}

/// The ram loses the same speed at either rate; and the weld takes from the two what it can hold before it breaks, `σ² / 2E`
/// in each cubic metre of a length as long as it is deep, on top of what the bar alone costs. All within the gate's 5 %.
#[test]
fn a_break_costs_the_ram_the_same_at_either_rate() {
    let steel = Material::STEEL;
    let strength = steel.ultimate_strength.value();
    let breaking = strength * strength / (2.0 * steel.youngs_modulus.value()) * SIDE.powi(3);
    let mut lost = Vec::new();
    for (hertz, steps) in [(240.0, 24), (960.0, 96)] {
        let ([speed, with], [_, without]) = (ram_through(hertz, steps, true), ram_through(hertz, steps, false));
        let took = with - without;
        assert!((took / breaking - 1.0).abs() < 0.05, "the weld took {took:.3} J at {hertz} Hz, {breaking:.3} by hand");
        lost.push(speed);
    }
    let off = (lost[0] / lost[1] - 1.0).abs();
    assert!(
        off <= 0.05,
        "the ram loses {:.4} m/s at 240 Hz and {:.4} at 960, {:.1} % apart",
        lost[0],
        lost[1],
        100.0 * off
    );
}

/// A steel ball flying at 0.5 m/s from a wall against the middle of a steel plate that a 20 mm square concrete tie holds
/// back: it pulls on the tie with some 3 kN, which parts it (1.2 kN does) and would not crush it (12 kN would). The
/// ball's and the plate's speeds after a step past the blow, with the tie's `x` running from the wall or back to it.
fn tie_pulled(back: bool) -> [f64; 2] {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, substeps: 1, ..Settings::default() });
    let at = |x: f64| Pose::at(DVec3::X * x);
    let wall = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::CONCRETE, at(0.0))).unwrap();
    let plate = Shape::cuboid(DVec3::new(0.05, 0.1, 0.1));
    let plate = w.add_body(&BodyDesc::dynamic(plate, Material::STEEL, at(1.0))).unwrap();
    let side = Meters::new(SIDE);
    let member = Member { section: Section::Rectangle { y: side, z: side }, material: Material::CONCRETE };
    let axis = if back { -DVec3::X } else { DVec3::X };
    let tie = JointDesc::new(JointKind::Fixed, DVec3::X * 0.5, DVec3::X * -0.5, axis).with_member(member);
    let tie = w.add_joint(wall, plate, &tie).unwrap();
    let ball = Shape::Sphere { radius: Meters::new(0.09) };
    let ball = w.add_body(&BodyDesc::dynamic(ball, Material::STEEL, at(0.859))).unwrap();
    w.launch(ball, at(0.859), (DVec3::X * 0.5, DVec3::ZERO), &[]).unwrap();
    for _ in 0..12 {
        w.step();
    }
    assert!(w.is_broken(tie), "the tie holds, back {back}: {:?}", w.joint_stress(tie));
    [ball, plate].map(|b| w.velocity(b).unwrap().0.x)
}

/// A tie that parts under a blow costs the same whichever way its joint's `x` runs along it.
#[test]
fn a_tie_pulled_apart_costs_the_same_whichever_way_its_x_runs() {
    let (from, back) = (tie_pulled(false), tie_pulled(true));
    for (a, b) in from.iter().zip(back) {
        assert!((a - b).abs() < 1e-9, "the ball and the plate at {from:?} m/s, with x back at {back:?}");
    }
}

/// The ram and its welded bar, or a heap of blocks falling on a floor 20 m off, or both in one world: where
/// each body stands and how fast it goes after 40 steps, the ram's and the bar's first, and whether a weld broke.
fn beside(ram: bool, heap: bool) -> (Vec<[DVec3; 3]>, bool) {
    let mut w = World::new(Settings { substeps: 1, ..Settings::default() });
    let at = |x: f64, y: f64| Pose::at(DVec3::new(x, y, 0.0));
    let (mut bodies, mut weld) = (Vec::new(), None);
    if ram {
        let wall = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.4)), Material::CONCRETE, at(0.0, 0.0));
        let wall = w.add_body(&wall).unwrap();
        let bar = Shape::cuboid(DVec3::new(0.1, 0.025, 0.025));
        let bar = w.add_body(&BodyDesc::dynamic(bar, Material::STEEL, at(0.5, 0.0))).unwrap();
        let member = Member {
            section: Section::Rectangle { y: Meters::new(SIDE), z: Meters::new(SIDE) },
            material: Material::STEEL,
        };
        let joint = JointDesc::new(JointKind::Fixed, DVec3::new(0.4, 0.0, 0.0), DVec3::new(-0.1, 0.0, 0.0), DVec3::X);
        weld = Some(w.add_joint(wall, bar, &joint.with_member(member)).unwrap());
        let start = at(0.62, 0.3);
        let ram = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.15)), Material::STEEL, start)).unwrap();
        w.launch(ram, start, (DVec3::new(0.0, -5.0, 0.0), DVec3::ZERO), &[]).unwrap();
        bodies.extend([bar, ram]);
    }
    if heap {
        let floor = BodyDesc::fixed(Shape::cuboid(DVec3::new(4.0, 0.2, 4.0)), Material::CONCRETE, at(20.0, -0.1));
        w.add_body(&floor).unwrap();
        for k in 0..4_u32 {
            let block = Shape::cuboid(DVec3::new(0.2, 0.16, 0.24));
            let place = at(20.0 + 0.07 * f64::from(k), 0.1 + 0.17 * f64::from(k));
            bodies.push(w.add_body(&BodyDesc::dynamic(block, Material::STEEL, place)).unwrap());
        }
    }
    for _ in 0..40 {
        w.step();
    }
    let told = |b: crate::BodyId| {
        let (v, spin) = w.velocity(b).unwrap();
        [w.pose(b).unwrap().position, v, spin]
    };
    (bodies.into_iter().map(told).collect(), weld.is_some_and(|j| w.is_broken(j)))
}

/// A step taken again for a break is solved again only for what the break can reach (decision §1510): a heap falling
/// 20 m away comes out to the last bit as it does with no ram in its world, and the ram as it does without the heap, but
/// for the rounding of what is solved four at a time.
#[test]
fn a_break_leaves_what_it_cannot_reach_as_it_was_solved() {
    let ((ram, broke), (heap, _), (both, broke_too)) = (beside(true, false), beside(false, true), beside(true, true));
    assert!(broke && broke_too, "the weld broke: {broke} alone, {broke_too} beside the heap");
    let (struck, fallen) = both.split_at(ram.len());
    assert_eq!(fallen, heap);
    assert!(heap[0][0].y > 0.075, "the heap stands on its floor: {}", heap[0][0].y);
    for (with, alone) in struck.iter().flatten().zip(ram.iter().flatten()) {
        assert!((*with - *alone).length() < 1e-12, "{with} beside the heap, {alone} alone");
    }
}

/// A wall of twenty steel blocks, each 0.3 m square and welded to the one below by a 6 mm square weld, with a 2 t
/// block on top, stepped at `hertz` for one second. Returns how many of its welds have broken. The welds are far too
/// weak for the load, so a front runs down the wall from the top.
fn a_wall_coming_down(hertz: f64) -> (usize, Vec<f64>) {
    let mut w = World::new(Settings { step: Seconds::new(1.0 / hertz), substeps: 1, ..Settings::default() });
    let (side, blocks) = (0.3, 20_u32);
    let shape = Shape::cuboid(DVec3::splat(side / 2.0));
    w.add_body(&BodyDesc::fixed(
        Shape::cuboid(DVec3::new(4.0, 0.2, 4.0)),
        Material::CONCRETE,
        Pose::at(DVec3::new(0.0, -0.2, 0.0)),
    ))
    .unwrap();
    let member = Member {
        section: Section::Rectangle { y: Meters::new(0.006), z: Meters::new(0.006) },
        material: Material::STEEL,
    };
    let (mut below, mut welds) = (None, Vec::new());
    for k in 0..blocks {
        let at = DVec3::new(0.0, side * (f64::from(k) + 0.5), 0.0);
        let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at))).unwrap();
        if let Some(under) = below {
            let half = DVec3::Y * (side / 2.0);
            let desc = JointDesc::new(JointKind::Fixed, half, -half, DVec3::Y).with_member(member);
            welds.push(w.add_joint(under, body, &desc).unwrap());
        }
        below = Some(body);
    }
    let top = DVec3::new(0.0, side * f64::from(blocks) + 0.4, 0.0);
    let heavy = Shape::cuboid(DVec3::new(0.4, 0.4, 0.4));
    let lump = w.add_body(&BodyDesc::dynamic(heavy, Material::STEEL, Pose::at(top))).unwrap();
    if let Some(under) = below {
        let desc =
            JointDesc::new(JointKind::Fixed, DVec3::Y * (side / 2.0), -DVec3::Y * 0.4, DVec3::Y).with_member(member);
        welds.push(w.add_joint(under, lump, &desc).unwrap());
    }
    let (mut steps, mut gone, mut when) = (0_u32, 0, Vec::new());
    while f64::from(steps) < hertz * 2.0 {
        w.step();
        steps += 1;
        let now = welds.iter().filter(|&&j| w.is_broken(j)).count();
        for _ in gone..now {
            when.push(f64::from(steps) / hertz);
        }
        gone = now;
        if gone == welds.len() {
            break;
        }
    }
    (gone, when)
}

/// A front down a wall of welded blocks keeps its own clock: at 240, 480 and 960 Hz the first weld goes at 0.1875,
/// 0.1875 and 0.1885 s (0.5 % apart) and the last of twenty at 0.9167, 0.9104 and 1.0010 s (9.2 % apart), measured on
/// 2026-12-25. A member breaking is checked at the end of its step and only the worst of a load path goes in one
/// (`world/breaks.rs`, §436), so a step-paced front was the thing to fear here; what paces this one instead is the
/// time the stack above takes to load the next weld, which is the physics. Where many members of ONE path are past
/// their ultimate at once, as in the rubble of scene G, the cap does bind and the count a second does follow the rate
/// (decision §1457).
#[test]
fn a_front_down_a_wall_keeps_its_own_clock_at_any_step_rate() {
    let (slow, quick) = (a_wall_coming_down(240.0), a_wall_coming_down(960.0));
    assert_eq!((slow.0, quick.0), (20, 20), "welds gone at 240 Hz and at 960 Hz");
    let first = |w: &(usize, Vec<f64>)| w.1.first().copied().unwrap_or(f64::NAN);
    let last = |w: &(usize, Vec<f64>)| w.1.last().copied().unwrap_or(f64::NAN);
    let apart = |a: f64, b: f64| (a / b - 1.0).abs();
    assert!(apart(first(&slow), first(&quick)) < 0.02, "first break {} s then {} s", first(&slow), first(&quick));
    assert!(apart(last(&slow), last(&quick)) < 0.15, "last break {} s then {} s", last(&slow), last(&quick));
}
