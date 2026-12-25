use kn_math::DVec3;

/// The monster machine, coupled (its hoist rope and chain slings, its jib's and arms' loop joints, its hydraulics
/// on their ports), stepped on one thread and on every core, is bit for bit the same in everything it carries:
/// the world's kept impulses, rope lengths, sleep flags and loop armature, and every network element's state (the
/// determinism audit of 2026-12-11, R1: the gate once compared a box pile's positions only).
#[test]
fn the_coupled_machine_is_the_same_on_one_thread_and_many() {
    let [one, wide] = crate::bench::determinism(crate::Kind::Machine, 1, 1, 6);
    assert!(wide.is_some() && wide == one, "{wide:?} against {one:?}");
}

/// Scene A starts with no body inside another it collides with, deeper than 1 mm, at scales 1 and 2: its tag weights
/// started 0.12 m inside its left tyres, were thrown out at the solver's push speed and then hung against the rubber
/// (the round 11b review, finding 2).
#[test]
fn the_machine_starts_with_nothing_inside_anything() {
    for k in [1, 2] {
        let mut world = super::coupled_world();
        let built = super::run::Machine::build(&mut world, DVec3::ZERO, k, 1, 1);
        assert!(built.is_some(), "scale {k} did not build");
        if let Some((a, b, depth)) = world.deepest_overlap() {
            let (sa, sb) = (world.shape(a), world.shape(b));
            let (pa, pb) = (world.pose(a).map(|p| p.position), world.pose(b).map(|p| p.position));
            assert!(depth.value() < 1e-3, "scale {k}: {sa:?} at {pa:?} is {depth:?} inside {sb:?} at {pb:?}");
        }
    }
}

/// Scene A is a machine someone could build: no part inside another by more than 1 mm, whatever their collision
/// groups (its parts share one, and never collide), but for pairs joined directly by a joint and members welded into
/// one rigid part; and every joint's anchor on the metal of both its parts, to 1 mm. Its wishbones' inner 0.2 m and
/// their pivots stood inside the axle bracket, and its wheels hung on hinges 0.25 m outboard of their knuckles, in the
/// air (the round 12 review, finding 9). At scales 1 and 2.
#[test]
fn the_machine_has_no_part_inside_another_and_every_pin_on_metal() {
    for k in [1, 2] {
        buildable(k);
    }
}

/// The machine at scale `k` passes [`the_machine_has_no_part_inside_another_and_every_pin_on_metal`].
fn buildable(k: u32) {
    let mut world = super::coupled_world();
    assert!(super::run::Machine::build(&mut world, DVec3::ZERO, k, 1, 1).is_some(), "scale {k} did not build");
    let ids: Vec<_> = world.bodies().collect();
    let found = world.overlaps_among(&ids, kn_units::Meters::new(1e-3));
    let list: Vec<String> = found
        .iter()
        .map(|&(a, b, depth)| {
            let (sa, sb) = (world.shape(a), world.shape(b));
            let (pa, pb) = (world.pose(a).map(|p| p.position), world.pose(b).map(|p| p.position));
            format!("{sa:?} at {pa:?} is {depth:?} inside {sb:?} at {pb:?}")
        })
        .collect();
    assert!(list.is_empty(), "scale {k}: {} overlaps:\n{}", list.len(), list.join("\n"));
    let off: Vec<String> = world
        .joints()
        .collect::<Vec<_>>()
        .into_iter()
        .filter_map(|j| {
            let gap = world.anchor_gap(j).map_or(0.0, |g| g.value());
            let at = world.joint_frame(j).map(|f| f.position);
            (gap >= 1e-3).then(|| format!("joint {j:?} at {at:?} is {gap:.3} m off its parts"))
        })
        .collect();
    assert!(off.is_empty(), "scale {k}: {} pins off their parts:\n{}", off.len(), off.join("\n"));
}

/// Every axle line's steering cylinder stands at mid-stroke with the wheels straight: each line steers both ways, and
/// no stop's row is active while the wheels run straight (#80; they were built retracted, on the lower stop).
#[test]
fn the_steering_cylinders_start_at_mid_stroke() {
    let mut world = super::coupled_world();
    assert!(super::run::Machine::build(&mut world, DVec3::ZERO, 1, 1, 1).is_some(), "the machine did not build");
    let mid: Vec<f64> = world
        .joints()
        .collect::<Vec<_>>()
        .into_iter()
        .filter_map(|j| match world.joint_motion(j) {
            Some(kn_physics::JointMotion::Sliding { travel, .. }) => Some(travel.value()),
            _ => None,
        })
        .filter(|&t| (t - 0.03).abs() < 1e-9)
        .collect();
    assert_eq!(mid.len(), 6, "{} steering cylinders at mid-stroke, six axle lines", mid.len());
}

/// Nothing on the carrier lies where the superstructure, or anything it carries, sweeps as it slews: both are in the
/// machine's collision group, so they would pass through each other unseen (the round 11b review, finding 5: its tag
/// drums and knuckle arms' bases stood inside the deck's 2.28 m sweep). Each body is taken as its bounding box; a
/// superstructure body sweeps the ring between its box's nearest and farthest reach from the slew's axis, over its
/// box's heights. Boxes may touch, never overlap by more than 1 mm. Carrier bodies on the ground side of the slewing
/// ring's plane are the carrier's; the loose hook, load and ball hang on ropes and collide with everything.
#[test]
fn nothing_on_the_carrier_lies_in_the_slew_sweep() {
    let mut world = super::coupled_world();
    let built = super::run::Machine::build(&mut world, DVec3::ZERO, 1, 1, 1);
    let Some((machine, _)) = built else { panic!("the machine did not build") };
    let ids: Vec<_> = world.bodies().collect();
    let bounds = |b| -> Option<(DVec3, DVec3)> {
        let (shape, pose) = (world.shape(b)?, world.pose(b)?);
        let m = kn_math::DMat3::from_quat(pose.rotation);
        let h = shape.local_half_extents();
        let half = DVec3::new(m.row(0).abs().dot(h), m.row(1).abs().dot(h), m.row(2).abs().dot(h));
        Some((pose.position - half, pose.position + half))
    };
    // The slew's axis: vertical through x 1, z 0 (`frame::upper`).
    let reach = |(lo, hi): (DVec3, DVec3)| {
        let (dx, dz) = ((1.0 - hi.x).max(lo.x - 1.0).max(0.0), (0.0 - hi.z).max(lo.z).max(0.0));
        let far = ((lo.x - 1.0).abs().max((hi.x - 1.0).abs()), lo.z.abs().max(hi.z.abs()));
        ((dx * dx + dz * dz).sqrt(), (far.0 * far.0 + far.1 * far.1).sqrt())
    };
    let (carrier, slewing) = machine.parts.clone();
    for &c in &ids[carrier] {
        let Some(cb) = bounds(c) else { continue };
        let (c_near, c_far) = reach(cb);
        for &s in &ids[slewing.clone()] {
            let Some(sb) = bounds(s) else { continue };
            let (s_near, s_far) = reach(sb);
            let heights = sb.1.y.min(cb.1.y) - sb.0.y.max(cb.0.y);
            let radii = s_far.min(c_far) - s_near.max(c_near);
            assert!(
                heights <= 1e-3 || radii <= 1e-3,
                "{:?} at {:?} lies in the sweep of {:?} at {:?}: {heights:.3} m of height, {radii:.3} m of reach",
                world.shape(c),
                world.pose(c).map(|p| p.position),
                world.shape(s),
                world.pose(s).map(|p| p.position),
            );
        }
    }
}

/// Scene A worked for 10 s, its valves moving from 4 s: no fault, and every loop joint shut within 0.4 mm at every step.
/// At 4.3 s a steering cylinder met its end: its chambers' volumes, clamped there, stopped following the rod, its
/// drive line's damping fell from 270 kN·s/m to zero, and the light rod took the line's 27 kN alone. Thrown to 43 m/s
/// in a substep, it was projected through its linkage to the other assembly, a loop opened 5 m, and the machine
/// faulted at every step after (the asweep spike; `kn-net-fluid`'s `cylinder.rs`). Projected once a substep, the ring
/// between its slings stood 1.5 mm open at step 1,177 with its motors slipping 2.04 % and 0.4 mm at 2 (§527);
/// it stands 0.32 mm open there since a slipping joint moves by half its friction's push (§864).
#[test]
fn the_machine_works_ten_seconds_with_no_fault_and_its_loops_shut() {
    let mut scene = crate::scenes::machine::single(1, 1);
    let mut widest = 0.0_f64;
    for step in 0..2400 {
        use crate::Scene;
        scene.step();
        let w = &scene.stage().world;
        assert_eq!(w.faults(), 0, "a fault at step {step}");
        let gap = w.worst_loop_gap().map_or(0.0, |(_, g)| g.value());
        widest = widest.max(gap);
        assert!(gap < 4e-4, "a loop open {gap} m at step {step}");
    }
    assert!(widest > 0.0, "no loop joint read");
}

/// The rotor spike's finding: one plain box at 50 m/s far from scene A, pushed each step, changed A's steps (461 of
/// 1,200 differed, on a core that faulted at 4.3 s). Each island's motion must depend on its own state alone: A's
/// bodies' poses and velocities are the same, bit for bit, with the box flying 200 m away and without it, and its
/// steps split the same (none split). The split decision itself is still the world's (`World::substeps_needed`): an
/// island whose read link turns fast enough splits every island's step (#40, decisions §38).
#[test]
fn a_box_flying_far_away_changes_nothing_of_the_machine() {
    use crate::Scene;
    use kn_physics::{BodyDesc, Material, Pose, Shape};
    let run = |boxed: bool| {
        let mut scene = crate::scenes::machine::single(1, 1);
        let ours: Vec<_> = scene.stage().world.bodies().collect();
        let flying = boxed.then(|| {
            let mut d = BodyDesc::dynamic(
                Shape::cuboid(DVec3::splat(0.5)),
                Material::STEEL,
                Pose::at(DVec3::new(0.0, 300.0, 200.0)),
            );
            d.velocity = DVec3::X * 50.0;
            scene.stage_mut().world.add_body(&d)
        });
        let mut trace = Vec::new();
        for _ in 0..1200 {
            if let Some(Ok(b)) = flying {
                let w = &mut scene.stage_mut().world;
                let at = w.pose(b).map_or(DVec3::ZERO, |p| p.position);
                // Pushed against gravity, so it flies level at 50 m/s.
                w.apply_force(b, DVec3::Y * 9.806_65 * 1000.0, at);
            }
            scene.step();
            let w = &scene.stage().world;
            let mut h = crate::Hasher::default();
            for &b in &ours {
                if let (Some(p), Some((v, om))) = (w.pose(b), w.velocity(b)) {
                    h.vec(p.position);
                    h.vec(v);
                    h.vec(om);
                }
            }
            trace.push((h.finish(), w.substeps_last()));
        }
        trace
    };
    let (alone, beside) = (run(false), run(true));
    let differ = alone.iter().zip(&beside).position(|(a, b)| a != b);
    assert_eq!(differ, None, "the machine's step {differ:?} differs with a box flying 200 m away");
}

/// #98: two of the fleet's and scene F's machines steer at about 1 m/s at the cylinder and slam it into its stop at full
/// lock near 5.7 s: the thirteenth (seed 13, at the origin) and the twenty-first (seed 21, 120 m along z, as in F). The
/// stop's and the rod's ball's impulses that substep are the linkage's momentum, a transient of one substep, and they
/// balance each other on the light rod. Held through the next substep's free motion as forces (`kn-constraint`,
/// `held.rs`), they no longer balanced on the light cylinder: in the first, the next substep's answer to them, held in
/// turn, threw the cylinder across at 100 m/s; in the second, with the ball's impulse held only as far as it
/// persisted but the stop's held whole, the 4 kN·s on the stop drove the 20 kg the stop then saw at 254 m/s. Each
/// opened its ball by 0.2 m within a free motion and was projected onto the linkage's other assembly, faulting at every
/// step after. Each worked 7 s alone: no fault, and every loop joint shut within 0.4 mm at every step.
#[test]
fn a_machine_slamming_its_steering_into_the_stop_keeps_its_loops_shut() {
    use crate::composite::{Composite, Part};
    for (seed, z) in [(13_u64, 0.0), (21, 120.0)] {
        let mut stage = crate::Stage::new(super::coupled_world());
        let parts: Vec<Box<dyn Part>> = super::Worked::add(&mut stage, DVec3::new(0.0, 0.0, z), 1, 1, seed)
            .into_iter()
            .map(|w| -> Box<dyn Part> { Box::new(w) })
            .collect();
        let mut scene = Composite::new(stage, parts, 4);
        for step in 0..1680 {
            crate::Scene::step(&mut scene);
            let w = &scene.stage().world;
            assert_eq!(w.faults(), 0, "seed {seed}: a fault at step {step}");
            let gap = w.worst_loop_gap().map_or(0.0, |(_, g)| g.value());
            assert!(gap < 1e-3, "seed {seed}: a loop open {gap} m at step {step}");
        }
    }
}
