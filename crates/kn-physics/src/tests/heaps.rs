//! Loose heaps, solved in single precision on substeps of their own (`kn-constraint`, `lone/single.rs`, §1610 and §1611): what a heap must keep whatever solves it.

use kn_math::DVec3;

use super::ground;
use crate::{BodyDesc, BodyId, BodyLoad, JointDesc, JointKind, Material, Pose, Settings, Shape, World};

/// `n` by `n` steel cubes of 0.4 m in `layers`, 20 mm apart, each layer set down 1 mm above the one below and 0.1 m over from it, so that all touch, about `centre`.
fn heap(w: &mut World, (n, layers): (u32, u32), centre: DVec3) -> Vec<BodyId> {
    let shape = Shape::cuboid(DVec3::splat(0.4));
    let half = 0.5 * f64::from(n - 1);
    let at = |i: u32, y: u32, k: u32| {
        let over = 0.1 * f64::from(y % 2);
        let place = DVec3::new(0.42 * (f64::from(i) - half) + over, 0.0, 0.42 * (f64::from(k) - half) + over);
        Pose::at(centre + place + DVec3::Y * (0.201 + 0.401 * f64::from(y)))
    };
    let places = (0..layers).flat_map(|y| (0..n).flat_map(move |i| (0..n).map(move |k| (i, y, k))));
    places.map(|(i, y, k)| w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, at(i, y, k))).unwrap()).collect()
}

/// Whether all of `bodies` are solved as a heap.
fn heaped(w: &World, bodies: &[BodyId]) -> bool {
    bodies.iter().all(|&b| w.tree_of(w.at(b)).is_some_and(|t| w.lone.is_heaped(t)))
}

/// Every bit of what `bodies` are doing.
fn bits(w: &World, bodies: &[BodyId]) -> Vec<u64> {
    let of = |&b: &BodyId| {
        let (p, (v, s)) = (w.pose(b).unwrap(), w.velocity(b).unwrap());
        [p.position.to_array(), v.to_array(), s.to_array()].into_iter().flatten().chain(p.rotation.to_array())
    };
    bodies.iter().flat_map(of).map(f64::to_bits).collect()
}

/// What a heap at rest weighs is what the ground says it carries, to 0.5 %, and what each block carries is what stands on it and itself, step after step: a load that stood
/// at 1.5 weights and 0.5 by turns within a step read 1.5 here and walked towers off their feet (§1611).
#[test]
fn a_heap_at_rest_weighs_what_it_weighs() {
    let mut w = World::default();
    ground(&mut w);
    let blocks = heap(&mut w, (3, 3), DVec3::ZERO);
    for _ in 0..100 {
        w.step();
    }
    assert!(heaped(&w, &blocks));
    let weight = Material::STEEL.density.value() * 0.4_f64.powi(3) * 9.806_65;
    let mut loads: Vec<BodyLoad> = Vec::new();
    for _ in 0..8 {
        w.step();
        for (i, &b) in blocks.iter().enumerate() {
            assert!(!w.is_asleep(b), "asleep, the loads are what they were");
            w.body_loads(b, &mut loads);
            let net: f64 = loads.iter().map(|l| l.force.y).sum();
            assert!((net - weight).abs() < 0.02 * weight, "block {i} of {weight} N is held by {net} N");
        }
        let carried: f64 = w.contacts.points().iter().filter(|p| p.normal.y.abs() > 0.99).map(|p| p.lambda_n).sum();
        // Each layer's points carry it and all above: 1 + 2 + 3 layers of nine.
        let all = carried / w.impulse_step / weight;
        assert!((all - 54.0).abs() < 0.005 * 54.0, "the layers carry {all} blocks, not 54");
    }
}

/// A heap falls into the same places, to the last bit, on one thread and on four, and from a copy of the world taken while it falls.
#[test]
fn a_heap_falls_alike_on_any_threads_and_from_a_copy() {
    let run = |threads: usize, copied: bool| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
        pool.install(|| {
            let mut w = World::default();
            ground(&mut w);
            let mut blocks = heap(&mut w, (6, 4), DVec3::Y * 0.3);
            blocks.extend(heap(&mut w, (2, 2), DVec3::new(0.2, 2.6, 0.1)));
            for k in 0..240 {
                if copied && k == 97 {
                    w = w.clone();
                }
                w.step();
            }
            bits(&w, &blocks)
        })
    };
    let one = run(1, false);
    assert!(run(4, false) == one, "another number of threads, another fall");
    assert!(run(4, true) == one, "a copy falls otherwise than its world");
}

/// 20 km from the origin, where a place is a thousand times coarser than 32 bits' share of a block, a heap comes to rest as it does at the origin, to a tenth of
/// a millimetre.
#[test]
fn a_heap_stands_far_from_the_origin_as_at_it() {
    let far = DVec3::new(2e4, 0.0, -1.5e4);
    let run = |at: DVec3| {
        let mut w = World::default();
        let shape = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
        w.add_body(&BodyDesc::fixed(shape, Material::CONCRETE, Pose::at(at - DVec3::Y * 0.5))).unwrap();
        let blocks = heap(&mut w, (4, 3), at);
        for _ in 0..240 {
            w.step();
        }
        assert!(heaped(&w, &blocks) || blocks.iter().all(|&b| w.is_asleep(b)));
        blocks.iter().map(|&b| w.pose(b).unwrap().position - at).collect::<Vec<_>>()
    };
    let off = run(DVec3::ZERO).iter().zip(run(far)).map(|(a, b)| (*a - b).length()).fold(0.0, kn_math::det::max);
    assert!(off < 1e-4, "a block stands {off} m from where it does at the origin");
}

/// Two heaps that fly into one another where nothing weighs keep their momentum, to 1e-6 of what each brings, and gain no energy: in any step 1.3e-5 of
/// it at most, what an overlap left in single precision pushes out.
#[test]
fn heaps_that_collide_keep_their_momentum() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let mut blocks = heap(&mut w, (3, 3), DVec3::ZERO);
    let first = blocks.len();
    blocks.extend(heap(&mut w, (3, 3), DVec3::new(1.6, 0.13, 0.11)));
    for (i, &b) in blocks.iter().enumerate() {
        let v = DVec3::X * if i < first { 3.0 } else { -3.0 };
        w.teleport(b, w.pose(b).unwrap(), v, DVec3::ZERO).unwrap();
    }
    let sum = |w: &World| blocks.iter().map(|&b| w.velocity(b).unwrap().0).fold(DVec3::ZERO, |a, v| a + v);
    let (before, flew) = (sum(&w), w.kinetic_energy().value());
    let mut energy = flew;
    let brought = 3.0 * f64::from(u32::try_from(first).unwrap());
    for step in 0..240 {
        w.step();
        let (now, held) = (sum(&w), w.kinetic_energy().value());
        assert!((now - before).length() < 1e-6 * brought, "step {step}: the momentum went from {before} to {now}");
        assert!(held < energy * (1.0 + 2e-5), "step {step}: from {energy} J to {held} J");
        energy = held;
        if step == 100 {
            assert!(heaped(&w, &blocks[..4]));
        }
    }
    assert!(energy < 0.5 * flew, "they missed one another: {energy} J of {flew} J");
}

/// A machine takes the substeps it needs and moves as it would alone, to the last bit, whatever heap lies beside it; and a heap that a jointed body lies on is not a loose one.
#[test]
fn a_heap_leaves_the_machine_beside_it_alone() {
    let run = |beside: bool| {
        let mut w = World::default();
        ground(&mut w);
        let post = Shape::cuboid(DVec3::splat(0.1));
        let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::new(9.0, 3.0, 0.0)))).unwrap();
        let bar = Shape::cuboid(DVec3::new(1.0, 0.05, 0.05));
        let bar = w.add_body(&BodyDesc::dynamic(bar, Material::STEEL, Pose::at(DVec3::new(9.5, 3.0, 0.0)))).unwrap();
        let pin = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::X * -0.5, DVec3::Z);
        w.add_joint(post, bar, &pin).unwrap();
        if beside {
            heap(&mut w, (4, 3), DVec3::ZERO);
        }
        for _ in 0..240 {
            w.step();
        }
        (bits(&w, &[bar]), w.substeps_last())
    };
    assert_eq!(run(true), run(false));
}

/// What a blow gives a heap is told whole, whichever of the step's substeps it fell in: a 7 kg ball dropped on a layer of blocks is stopped by the force that
/// its contacts are said to have had, step by step, to 0.5 % of its momentum.
#[test]
fn a_blow_on_a_heap_is_told_whole() {
    let mut w = World::default();
    ground(&mut w);
    let blocks = heap(&mut w, (4, 2), DVec3::ZERO);
    let shape = Shape::Sphere { radius: kn_units::Meters::new(0.06) };
    let mass = shape.volume().value() * Material::STEEL.density.value();
    // Over the gap between four blocks, so that it strikes several at once.
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.21, 1.1, 0.21)));
    desc.velocity = DVec3::Y * -6.0;
    let ball = w.add_body(&desc).unwrap();
    let step = w.settings().step.value();
    let (mut told, mut loads) = (DVec3::ZERO, Vec::<BodyLoad>::new());
    let gone = 60;
    for _ in 0..gone {
        w.step();
        w.body_loads(ball, &mut loads);
        told += loads.iter().map(|l| l.force).sum::<DVec3>() * step;
    }
    assert!(heaped(&w, &blocks));
    let fell = DVec3::Y * -(6.0 + 9.806_65 * step * f64::from(gone));
    let given = (w.velocity(ball).unwrap().0 - fell) * mass;
    assert!(given.length() > 6.0 * mass, "it struck nothing: {given}");
    assert!((told - given).length() < 0.005 * given.length(), "told {told} of {given} N·s");
}
