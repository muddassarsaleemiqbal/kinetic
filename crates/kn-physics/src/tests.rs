//! The core's few tests, each against a hand calculation or a published reference within a stated tolerance.

use kn_math::DVec3;
use kn_units::{Meters, NewtonMeters};

use crate::*;

mod active;
mod blocked;
mod branches;
mod breaks;
mod composite;
mod detect;
mod edit;
mod found;
mod friction;
mod limits;
mod momentum;
mod pour;
mod rest;
mod rolling;
mod ropes;
mod settle;
mod slender;
mod spin;
mod split;
mod stops;
mod welds;

/// Steps `w` through a sixtieth of a second. The tests' step counts are sixtieths: they were written when the core
/// stepped at 60 Hz with four substeps, and its default is now 240 Hz with one, the same substep (decisions §28).
fn sixtieth(w: &mut World) {
    let step = w.settings().step.value();
    let mut t = 0.0;
    while t < 1.0 / 60.0 - 1e-9 {
        w.step();
        t += step;
    }
}

fn ground(w: &mut World) -> BodyId {
    let shape = Shape::cuboid(DVec3::new(100.0, 1.0, 100.0));
    w.add_body(&BodyDesc::fixed(shape, Material::CONCRETE, Pose::at(DVec3::new(0.0, -0.5, 0.0)))).unwrap()
}

/// A simple pendulum's small-amplitude period is 2π√(L/g), and `1 + θ₀²/16` longer at amplitude `θ₀` (Thornton
/// and Marion, *Classical Dynamics of Particles and Systems*, 5th ed., section 4.4, the plane pendulum). A 20 mm steel ball on a 1 m massless link released at 0.05 rad: the physical-pendulum and
/// amplitude corrections, (L² + 2r²/5)/L² and 1 + θ₀²/16, add 0.03 %. Tolerance 0.1 %.
#[test]
fn pendulum_period_matches_two_pi_root_l_over_g() {
    let mut w = World::default();
    let pivot = DVec3::new(0.0, 3.0, 0.0);
    let anchor =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(pivot))).unwrap();
    let (l, r, theta) = (1.0, 0.02, 0.05_f64);
    let bob_at = pivot + DVec3::new(l * theta.sin(), -l * theta.cos(), 0.0);
    let ball = Shape::Sphere { radius: Meters::new(r) };
    let bob = w.add_body(&BodyDesc::dynamic(ball, Material::STEEL, Pose::at(bob_at))).unwrap();
    let joint = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, pivot - bob_at, DVec3::Z);
    w.add_joint(anchor, bob, &joint).unwrap();
    let dt = 1.0 / 60.0;
    let (mut last_x, mut crossings) = (bob_at.x, Vec::new());
    for k in 1..=1200 {
        sixtieth(&mut w);
        let x = w.pose(bob).unwrap().position.x;
        if last_x < 0.0 && x >= 0.0 {
            crossings.push(dt * (f64::from(k - 1) + last_x / (last_x - x)));
        }
        last_x = x;
    }
    let periods: Vec<f64> = crossings.windows(2).map(|p| p[1] - p[0]).collect();
    let measured = periods.iter().sum::<f64>() / f64::from(u32::try_from(periods.len()).unwrap());
    let g = w.settings().g().value();
    let expected = core::f64::consts::TAU
        * (l / g).sqrt()
        * ((l * l + 0.4 * r * r) / (l * l)).sqrt()
        * (1.0 + theta * theta / 16.0);
    assert!(periods.len() >= 5, "{periods:?}");
    assert!((measured / expected - 1.0).abs() < 1e-3, "period {measured} s, expected {expected} s");
}

/// A cantilever's root bending stress is σ = M c / I (Gere & Goodno, eq. 5-13) with M = m_b g L/2 + m_t g L. A
/// 2 m steel beam of 100 × 100 mm (157 kg) welded to a wall, carrying a 0.3 m steel cube (212 kg) welded to its
/// tip. Tolerance 0.5 %.
#[test]
fn cantilever_root_stress_matches_mc_over_i() {
    let mut w = World::default();
    let wall = w
        .add_body(&BodyDesc::fixed(
            Shape::cuboid(DVec3::splat(0.4)),
            Material::CONCRETE,
            Pose::at(DVec3::new(-0.2, 2.0, 0.0)),
        ))
        .unwrap();
    let (l, b) = (2.0, 0.1);
    let beam_shape = Shape::cuboid(DVec3::new(l, b, b));
    let beam =
        w.add_body(&BodyDesc::dynamic(beam_shape, Material::STEEL, Pose::at(DVec3::new(l / 2.0, 2.0, 0.0)))).unwrap();
    let tip_shape = Shape::cuboid(DVec3::splat(0.3));
    let tip = w.add_body(&BodyDesc::dynamic(tip_shape, Material::STEEL, Pose::at(DVec3::new(l, 2.0, 0.0)))).unwrap();
    let section = Section::Rectangle { y: Meters::new(b), z: Meters::new(b) };
    let member = Member { section, material: Material::STEEL };
    let root = JointDesc::new(JointKind::Fixed, DVec3::new(0.2, 0.0, 0.0), DVec3::new(-l / 2.0, 0.0, 0.0), DVec3::X)
        .with_member(member);
    // Frames that do not meet are refused rather than snapped together: the anchor 0.1 m off the wall's face.
    let apart = JointDesc { anchor_parent: DVec3::new(0.3, 0.0, 0.0), ..root };
    assert_eq!(w.add_joint(wall, beam, &apart), Err(JointError::FramesApart));
    let root = w.add_joint(wall, beam, &root).unwrap();
    w.add_joint(beam, tip, &JointDesc::new(JointKind::Fixed, DVec3::new(l / 2.0, 0.0, 0.0), DVec3::ZERO, DVec3::X))
        .unwrap();
    sixtieth(&mut w);
    let g = w.settings().g().value();
    let (mb, mt) = (7850.0 * l * b * b, 7850.0 * 0.027);
    let moment = mb * g * l / 2.0 + mt * g * l;
    let expected = moment * (b / 2.0) / (b * b * b * b / 12.0);
    let stress = w.joint_stress(root).unwrap();
    assert!((stress.bending.value() / expected - 1.0).abs() < 5e-3, "{} Pa vs {expected} Pa", stress.bending.value());
    let load = w.joint_load(root).unwrap();
    assert!((load.shear().value() / ((mb + mt) * g) - 1.0).abs() < 5e-3, "shear {load:?}");
}

/// A scene with a stack, a chain and a rolling ball, run twice: every pose bit-identical.
#[test]
fn two_runs_are_bit_identical() {
    let run = || {
        let mut w = World::default();
        ground(&mut w);
        let mut bodies = Vec::new();
        for i in 0..6 {
            let pose = Pose::at(DVec3::new(0.01 * f64::from(i), 0.5 + f64::from(i), 0.0));
            bodies.push(w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::WOOD, pose)).unwrap());
        }
        let mut ball = BodyDesc::dynamic(
            Shape::Sphere { radius: Meters::new(0.3) },
            Material::STEEL,
            Pose::at(DVec3::new(-4.0, 0.3, 0.0)),
        );
        ball.velocity = DVec3::new(3.0, 0.0, 0.1);
        bodies.push(w.add_body(&ball).unwrap());
        bodies.extend(chain(&mut w, 12, DVec3::new(3.0, 4.0, 0.0)));
        for _ in 0..240 {
            sixtieth(&mut w);
        }
        bodies
            .iter()
            .flat_map(|b| {
                let p = w.pose(*b).unwrap();
                [p.position.x, p.position.y, p.position.z, p.rotation.x, p.rotation.w].map(f64::to_bits)
            })
            .collect::<Vec<u64>>()
    };
    assert_eq!(run(), run());
}

/// The packed solver keeps its bodies from one step to the next while nothing touches them: a world stepped on,
/// and one cloned before every step (a clone gathers and packs everything afresh), give the same bits through
/// settling, sleeping, a push, a teleport and the wake it causes; with contacts found every step, and every fourth
/// (a clone that kept the record of its packing but not the packing once stepped nothing).
#[test]
fn kept_bodies_match_a_fresh_gather() {
    let run = |fresh: bool, detect_steps: usize| {
        let mut w = World::new(Settings { detect_steps, ..Settings::default() });
        ground(&mut w);
        let mut bodies = Vec::new();
        for i in 0..6 {
            let pose = Pose::at(DVec3::new(0.02 * f64::from(i), 0.5 + 1.01 * f64::from(i), 2.0 * f64::from(i % 2)));
            bodies.push(w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::WOOD, pose)).unwrap());
        }
        let mut bits = Vec::new();
        for k in 0..400 {
            if k % 50 == 25 {
                w.apply_force(bodies[5], DVec3::new(40.0, 0.0, 0.0), DVec3::new(0.0, 0.0, 0.0));
            }
            if k == 200 {
                w.teleport(bodies[5], Pose::at(DVec3::new(0.0, 9.0, 0.0)), DVec3::ZERO, DVec3::ZERO).unwrap();
            }
            if fresh {
                w = w.clone();
            }
            sixtieth(&mut w);
            bits.extend(bodies.iter().flat_map(|b| {
                let p = w.pose(*b).unwrap();
                [p.position.x, p.position.y, p.position.z, p.rotation.x, p.rotation.w].map(f64::to_bits)
            }));
        }
        bits
    };
    for every in [1, 4] {
        assert_eq!(run(false, every), run(true, every), "contacts found every {every} steps");
    }
}

/// A chain of `n` 0.2 m steel capsule links hanging from a static anchor, laid out horizontally along +x.
fn chain(w: &mut World, n: usize, at: DVec3) -> Vec<BodyId> {
    let anchor = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at))).unwrap();
    let link = Shape::Capsule { half_length: Meters::new(0.07), radius: Meters::new(0.02) };
    let mut prev = (anchor, DVec3::ZERO);
    let mut out = Vec::new();
    for i in 0..n {
        let centre = at + DVec3::new(0.1 + 0.2 * f64::from(u32::try_from(i).unwrap()), 0.0, 0.0);
        let body = w.add_body(&BodyDesc::dynamic(link, Material::STEEL, Pose::at(centre))).unwrap();
        let joint = JointDesc::new(JointKind::Ball, prev.1, DVec3::new(-0.1, 0.0, 0.0), DVec3::X);
        w.add_joint(prev.0, body, &joint).unwrap();
        prev = (body, DVec3::new(0.1, 0.0, 0.0));
        out.push(body);
    }
    out
}

/// A 50-link chain released horizontally: its energy never grows (kinetic plus potential stays within 1 % of
/// the start, the solver only dissipates; no step adds more than 0.1 %) and its links never come apart (reduced
/// coordinates: < 1 µm). Its links strike each other as it whips: an impact's impulse held as a force through the
/// next substep's free motion added 9 to 160 J a step of its 8 kJ scale (contacts are not held now; `kn-constraint`,
/// `held.rs`).
#[test]
fn fifty_link_chain_keeps_its_energy_bounded_and_its_links_together() {
    let mut w = World::default();
    let links = chain(&mut w, 50, DVec3::new(0.0, 12.0, 0.0));
    let g = w.settings().g().value();
    let capsule = Shape::Capsule { half_length: Meters::new(0.07), radius: Meters::new(0.02) };
    let mass = MassProperties::of(&capsule, &Material::STEEL).mass.value();
    let energy = |w: &World| {
        let potential: f64 = links.iter().map(|b| mass * g * w.pose(*b).unwrap().position.y).sum();
        potential + w.kinetic_energy().value()
    };
    let start = energy(&w);
    let scale = 50.0 * mass * g * 10.0;
    let mut last = start;
    for step in 0..600 {
        sixtieth(&mut w);
        let now = energy(&w);
        assert!(now <= start + 0.01 * scale, "energy {now} grew from {start}");
        assert!(now - last <= 1e-3 * scale, "step {step}: energy rose {} J of a scale of {scale} J", now - last);
        last = now;
        for pair in links.windows(2) {
            let (a, b) = (w.pose(pair[0]).unwrap(), w.pose(pair[1]).unwrap());
            let gap = a.transform_point(DVec3::new(0.1, 0.0, 0.0)) - b.transform_point(DVec3::new(-0.1, 0.0, 0.0));
            assert!(gap.length() < 1e-6, "links apart by {} m", gap.length());
        }
    }
}

/// A three-stage gear train (10:30 teeth per stage, 27:1 overall) on four shafts hinged to a housing: driven, the
/// output turns at −1/27 of the input (Shigley's *Mechanical Engineering Design*, 10th ed., eq. 13-29), and with
/// the output held by a limit, a 10 N·m input holds 270 N·m there (losses-free gears). Tolerance 0.1 %.
#[test]
fn gear_train_holds_its_ratio_and_multiplies_torque() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let housing =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY)).unwrap();
    let mut shafts = Vec::new();
    for i in 0..4 {
        let x = 0.2 * f64::from(i);
        let disc = Shape::Capsule { half_length: Meters::new(0.02), radius: Meters::new(0.03 + 0.02 * f64::from(i)) };
        let body = w.add_body(&BodyDesc::dynamic(disc, Material::STEEL, Pose::at(DVec3::new(x, 0.0, 0.0)))).unwrap();
        let limits = (i == 3).then_some([kn_units::Radians::new(-0.5), kn_units::Radians::new(0.5)]);
        let joint = JointDesc::new(JointKind::Hinge { limits }, DVec3::new(x, 0.0, 0.0), DVec3::ZERO, DVec3::X);
        shafts.push(w.add_joint(housing, body, &joint).unwrap());
    }
    for pair in shafts.windows(2) {
        w.add_coupling(&CouplingDesc { terms: vec![(pair[0], 10.0), (pair[1], 30.0)] }).unwrap();
    }
    w.set_joint_drive(
        shafts[0],
        Drive::Torque { torque: NewtonMeters::new(10.0), damping: kn_units::NewtonMeterSecondsPerRadian::new(0.0) },
    );
    // One step: the output has turned about 0.07 rad, short of its stop.
    sixtieth(&mut w);
    let rate = |j: JointId| match w.joint_motion(j).unwrap() {
        JointMotion::Turning { rate, .. } => rate.value(),
        JointMotion::Sliding { .. } => unreachable!(),
    };
    let (w_in, w_out) = (rate(shafts[0]), rate(shafts[3]));
    assert!((w_out / w_in + 1.0 / 27.0).abs() < 1e-3 / 27.0, "ratio {} vs {}", w_out / w_in, -1.0 / 27.0);
    for _ in 0..600 {
        sixtieth(&mut w);
    }
    let held = w.joint_load(shafts[3]).unwrap().moment.x;
    assert!((held.abs() / 270.0 - 1.0).abs() < 1e-3, "output holds {held} N·m, expected 270");
}

/// A solid steel cylinder (0.3 m radius, 1 m long) laid on its side on the ground comes to rest with its centre
/// one radius up and its axis still level: the contact between a cylinder and a box is the line along its lowest
/// generator. Tolerance 1 mm and 0.1°.
#[test]
fn cylinder_lying_on_its_side_rests_at_its_radius() {
    let mut w = World::default();
    ground(&mut w);
    let shape = Shape::Cylinder { half_length: Meters::new(0.5), radius: Meters::new(0.3) };
    let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.0, 0.32, 0.0)))).unwrap();
    for _ in 0..120 {
        sixtieth(&mut w);
    }
    let pose = w.pose(body).unwrap();
    assert!((pose.position.y - 0.3).abs() < 1e-3, "centre at {} m, expected 0.3 m", pose.position.y);
    let tilt = (pose.rotation * DVec3::X).y.abs().asin();
    assert!(tilt < 0.1_f64.to_radians(), "axis tilted by {} rad", tilt);
}

/// A free 40 mm steel shaft spinning at 500 rad/s about its own axis (a principal axis), with a second shaft
/// lying 0.3 m beside it and no gravity, keeps its spin and its axis: Euler's equations give a steady spin about a
/// principal axis (Meriam & Kraige, *Dynamics*, section 7/12), and nothing touches it. Tolerance 1e-9 relative.
#[test]
fn spinning_shaft_beside_another_keeps_its_spin() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let shape = Shape::Cylinder { half_length: Meters::new(0.2), radius: Meters::new(0.02) };
    let mut spinning = BodyDesc::dynamic(shape, Material::STEEL, Pose::IDENTITY);
    spinning.angular_velocity = DVec3::new(500.0, 0.0, 0.0);
    let shaft = w.add_body(&spinning).unwrap();
    w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.0, 0.0, 0.34)))).unwrap();
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    let (v, omega) = w.velocity(shaft).unwrap();
    assert!((omega - DVec3::new(500.0, 0.0, 0.0)).length() < 500.0 * 1e-9, "spin {omega:?}");
    assert!(v.length() < 1e-9, "drifting at {v:?}");
}

/// A rope bridge: fourteen 0.45 m pine planks hinged edge to edge between two posts, hanging with half a metre of
/// slack, the last hinge closing the loop. The frictionless deck keeps swinging, but over a long time the posts'
/// vertical forces must average to its weight (the deck's momentum stays bounded), half on each by symmetry
/// (Meriam & Kraige, *Statics*, section 5/8): the closing hinge holds its half. Averaged over 10 s; tolerance 1 %.
#[test]
fn rope_bridge_hangs_from_both_posts() {
    let mut w = World::default();
    let posts = [-3.5, 3.5].map(|x| {
        w.add_body(&BodyDesc::fixed(
            Shape::cuboid(DVec3::new(0.5, 2.0, 1.6)),
            Material::CONCRETE,
            Pose::at(DVec3::new(x, 1.0, 0.0)),
        ))
        .unwrap()
    });
    let (planks, pitch) = (14_u32, 0.5);
    let angle = |a: f64, i: u32| -a + 2.0 * a * (f64::from(i) + 0.5) / f64::from(planks);
    let reach = |a: f64| (0..planks).map(|i| pitch * angle(a, i).cos()).sum::<f64>();
    let (mut lo, mut hi) = (0.0, 1.5);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if reach(mid) > 6.5 { lo = mid } else { hi = mid }
    }
    let a = 0.5 * (lo + hi);
    let mut point = DVec3::new(-3.25, 1.975, 0.0);
    let mut prev = (posts[0], point - DVec3::new(-3.5, 1.0, 0.0));
    let plank = Shape::cuboid(DVec3::new(0.45, 0.05, 1.2));
    let hinge = |p, c| JointDesc::new(JointKind::Hinge { limits: None }, p, c, DVec3::Z);
    let mut first = None;
    for i in 0..planks {
        let phi = angle(a, i);
        let next = point + DVec3::new(phi.cos(), phi.sin(), 0.0) * pitch;
        let pose = Pose::new((point + next) * 0.5, kn_math::DQuat::from_rotation_z(phi));
        let body = w.add_body(&BodyDesc::dynamic(plank, Material::WOOD, pose)).unwrap();
        let joint = w.add_joint(prev.0, body, &hinge(prev.1, DVec3::new(-pitch / 2.0, 0.0, 0.0))).unwrap();
        first.get_or_insert(joint);
        prev = (body, DVec3::new(pitch / 2.0, 0.0, 0.0));
        point = next;
    }
    let last = w.add_joint(prev.0, posts[1], &hinge(prev.1, point - DVec3::new(3.5, 1.0, 0.0))).unwrap();
    let joints = [first.unwrap(), last];
    let mut lift = [0.0; 2];
    for _ in 0..600 {
        sixtieth(&mut w);
        for (sum, &joint) in lift.iter_mut().zip(&joints) {
            *sum += (w.joint_frame(joint).unwrap().rotation * w.joint_load(joint).unwrap().force).y.abs() / 600.0;
        }
    }
    let weight =
        f64::from(planks) * MassProperties::of(&plank, &Material::WOOD).mass.value() * w.settings().g().value();
    for carried in lift {
        assert!((carried / (weight / 2.0) - 1.0).abs() < 0.01, "a post carries {carried} N of {weight} N");
    }
}

/// A drive that falls with speed, `τ = τ₀ − c ω`, on a free disc settles at `ω = τ₀ / c` with no overshoot, even
/// when the damping is far too stiff to apply explicitly: a 40 mm steel disc 10 mm thick (J = 1.97e-5 kg·m²) with
/// c = 0.5 N·m·s/rad has `c h / J` = 106 at a 1/240 s substep (an explicit step diverges above 2). The steady speed
/// is exact by hand: 20 N·m / 0.5 N·m·s/rad = 40 rad/s.
/// Tolerance 0.01 %.
#[test]
fn a_stiff_damped_drive_settles_at_its_torque_over_damping() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let housing =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY)).unwrap();
    let disc = Shape::Cylinder { half_length: Meters::new(0.005), radius: Meters::new(0.02) };
    let body = w.add_body(&BodyDesc::dynamic(disc, Material::STEEL, Pose::IDENTITY)).unwrap();
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    let joint = w.add_joint(housing, body, &hinge).unwrap();
    let damping = kn_units::NewtonMeterSecondsPerRadian::new(0.5);
    w.set_joint_drive(joint, Drive::Torque { torque: NewtonMeters::new(20.0), damping });
    let mut fastest = 0.0_f64;
    for _ in 0..120 {
        sixtieth(&mut w);
        if let Some(JointMotion::Turning { rate, .. }) = w.joint_motion(joint) {
            fastest = fastest.max(rate.value());
        }
    }
    let Some(JointMotion::Turning { rate, .. }) = w.joint_motion(joint) else { unreachable!() };
    assert!((rate.value() / 40.0 - 1.0).abs() < 1e-4, "{} rad/s", rate.value());
    assert!(fastest <= 40.0 * (1.0 + 1e-4), "overshot to {fastest} rad/s");
}

/// A joint between two bodies as they stand, its frames at world point `at` with x along world `axis`.
fn joint_here(w: &World, kind: JointKind, parent: BodyId, child: BodyId, at: DVec3, axis: DVec3) -> JointDesc {
    let (pp, pc) = (w.pose(parent).unwrap(), w.pose(child).unwrap());
    let frame = kn_math::DQuat::from_rotation_arc(DVec3::X, axis.normalize());
    let mut desc = JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = pp.inverse().transform_point(at);
    desc.frame_parent = pp.rotation.inverse() * frame;
    desc.anchor_child = pc.inverse().transform_point(at);
    desc.frame_child = pc.rotation.inverse() * frame;
    desc
}

/// The networks lab's hydraulic boom without its network: a 2.5 m aluminium boom hinged at its foot carries a 0.3 m
/// steel block (212 kg) at its tip; a steel barrel hinged to the ground pushes it through a rod on a slider (300 N of
/// seal friction, `limits` on its travel), the rod pinned to the boom 0.9 m out (the pin closes the loop). Returns
/// the world and the slider.
fn boom_on_a_cylinder(limits: Option<[Meters; 2]>) -> (World, JointId, BodyId) {
    boom_on_a_cylinder_off(limits, 0.0, false)
}

/// The boom of [`boom_on_a_cylinder`], its rod's slider placed `off` metres along the cylinder's axis from the pin;
/// with `carried`, on a 2.8 t steel bed resting on the ground (a free body, as a machine's carrier is) rather than
/// on the ground itself.
fn boom_on_a_cylinder_off(limits: Option<[Meters; 2]>, off: f64, carried: bool) -> (World, JointId, BodyId) {
    boom_on_a_cylinder_turned(limits, off, carried, kn_math::DQuat::IDENTITY)
}

/// [`boom_on_a_cylinder_off`] with the whole rig turned by `about` (a turn about the vertical keeps gravity in the
/// linkage's plane).
fn boom_on_a_cylinder_turned(
    limits: Option<[Meters; 2]>,
    off: f64,
    carried: bool,
    about: kn_math::DQuat,
) -> (World, JointId, BodyId) {
    use kn_math::DQuat;
    let mut w = World::default();
    let mut g = ground(&mut w);
    if carried {
        let bed = BodyDesc::dynamic(
            Shape::cuboid(DVec3::new(3.0, 0.1, 1.2)),
            Material::STEEL,
            Pose::new(DVec3::Y * 0.05, about),
        );
        g = w.add_body(&bed).unwrap();
    }
    let (pivot, base, rest) = (about * DVec3::new(0.6, 1.0, 0.0), about * DVec3::new(1.2, 0.25, 0.0), -0.15_f64);
    let ahead = about * DVec3::new(rest.cos(), rest.sin(), 0.0);
    let pin = pivot + ahead * 0.9;
    let dir = (pin - base).normalize();
    let turn = DQuat::from_rotation_arc(DVec3::X, dir);
    let z = about * DVec3::Z;
    let cyl = |r: f64, l: f64| Shape::Cylinder { half_length: Meters::new(l / 2.0), radius: Meters::new(r) };
    let barrel =
        w.add_body(&BodyDesc::dynamic(cyl(0.025, 0.5), Material::STEEL, Pose::new(base + dir * 0.25, turn))).unwrap();
    let rod =
        w.add_body(&BodyDesc::dynamic(cyl(0.011, 0.6), Material::STEEL, Pose::new(pin - dir * 0.3, turn))).unwrap();
    let boom_turn = about * DQuat::from_rotation_z(rest);
    let boom_shape = Shape::cuboid(DVec3::new(2.5, 0.1, 0.08));
    let boom = w
        .add_body(&BodyDesc::dynamic(boom_shape, Material::ALUMINIUM, Pose::new(pivot + ahead * 1.25, boom_turn)))
        .unwrap();
    let block = Shape::cuboid(DVec3::splat(0.3));
    let load = w
        .add_body(&BodyDesc::dynamic(
            block,
            Material::STEEL,
            Pose::new(pivot + ahead * 2.35 - DVec3::Y * 0.2, boom_turn),
        ))
        .unwrap();
    let hinge = JointKind::Hinge { limits: None };
    let d = joint_here(&w, hinge, g, barrel, base, z);
    w.add_joint(g, barrel, &d).unwrap();
    let mut d = joint_here(&w, JointKind::Slider { limits }, barrel, rod, pin + dir * off, dir);
    d.friction = JointFriction { force: kn_units::Newtons::new(300.0), ..JointFriction::default() };
    let slider = w.add_joint(barrel, rod, &d).unwrap();
    let d = joint_here(&w, hinge, g, boom, pivot, z);
    w.add_joint(g, boom, &d).unwrap();
    let d = joint_here(&w, hinge, rod, boom, pin, z);
    w.add_joint(rod, boom, &d).unwrap();
    let d = joint_here(&w, JointKind::Fixed, boom, load, pivot + ahead * 2.35 - DVec3::Y * 0.05, z);
    w.add_joint(boom, load, &d).unwrap();
    (w, slider, boom)
}

fn sliding(w: &World, slider: JointId) -> (f64, f64) {
    match w.joint_motion(slider) {
        Some(JointMotion::Sliding { travel, rate }) => (travel.value(), rate.value()),
        _ => (0.0, 0.0),
    }
}

/// The boom resting on its cylinder's bottom stop is lifted to its top stop: the oil's force rises by 500 N a step
/// to 30 kN with the stiff drive line the network hands the slider (`c` = 19 kN·s/m). The bottom stop pushes only
/// outward, so the rod may leave it but never pass it: its travel stays above −1 mm (it sank 1.6 mm before lifting
/// off, and in the lab 50 mm at 2 m/s, issue #14). At the top stop (400 mm) the closing pin holds the boom where
/// the geometry puts it: the cylinder's length 680.36 + 400 mm from its base pin swings the boom 28.1675° from
/// rest, by hand; tolerance 0.01° (the soft loop rows had let the pin open 4.9 mm under the boom's 13 kN).
#[test]
fn a_boom_lifted_by_its_cylinder_stays_within_its_stops_and_on_its_pin() {
    use kn_units::{NewtonSecondsPerMeter, Newtons};
    let (mut w, slider, boom) = boom_on_a_cylinder(Some([Meters::new(0.0), Meters::new(0.4)]));
    let (mut force, mut lowest) = (0.0_f64, 0.0_f64);
    for _ in 0..240 {
        force = (force + 500.0).min(30_000.0);
        let damping = NewtonSecondsPerMeter::new(19_000.0);
        w.set_joint_drive(slider, Drive::Force { force: Newtons::new(force), damping });
        sixtieth(&mut w);
        lowest = lowest.min(sliding(&w, slider).0);
    }
    assert!(lowest > -1e-3, "the rod passed its stop, to {lowest} m");
    let (travel, _) = sliding(&w, slider);
    assert!((travel - 0.4).abs() < 1e-6, "the rod stopped at {travel} m");
    let along = w.pose(boom).unwrap().rotation * DVec3::X;
    let swung = along.y.atan2(along.x).to_degrees() + 0.15_f64.to_degrees();
    assert!((swung - 28.1675).abs() < 0.01, "the boom swung {swung} degrees");
}

/// A planar linkage under planar loads carries no load out of its plane: the boom on its cylinder has every hinge
/// about z and gravity in its plane, so by statics (Meriam & Kraige, *Statics*, chapter 6) the pin that closes the
/// loop carries no force along its axis. On a free bed, as a machine's linkages are on its carrier, the pin's row
/// along its axis is held by the linkage's own hinges: its diagonal is only rounding, and measured against that
/// diagonal itself it looked independent of the other rows. Kept, it turned rounding-sized velocity errors into
/// impulses of 1e5 to 1e6 N·s on scene A's knuckle cylinders, held through the free motion as forces of
/// meganewtons, and the arms blew up at one substep (#58). Rod pulled hard into its lower stop, as those cylinders
/// were. Tolerance a thousandth of the pin's load in its plane: the milliradian within which a row counts as
/// dependent (`kn-constraint`, `dense.rs`).
#[test]
fn a_planar_linkage_carries_no_load_out_of_its_plane() {
    use kn_units::{NewtonSecondsPerMeter, Newtons};
    let (mut w, slider, _) = boom_on_a_cylinder_off(Some([Meters::new(0.0), Meters::new(0.4)]), 0.0, true);
    let pin = JointId(3);
    assert!(w.is_loop(pin));
    let (mut out, mut inside) = (0.0_f64, 0.0_f64);
    for _ in 0..240 {
        let damping = NewtonSecondsPerMeter::new(19_000.0);
        w.set_joint_drive(slider, Drive::Force { force: Newtons::new(-40_000.0), damping });
        sixtieth(&mut w);
        // The pin's frame has its x along the hinge's axis, world z.
        let f = w.joint_load(pin).unwrap().force;
        out = out.max(f.x.abs());
        inside = inside.max(DVec3::new(0.0, f.y, f.z).length());
    }
    assert!(inside > 1e3, "the pin carried only {inside} N in its plane");
    assert!(out < 1e-3 * inside, "the pin carried {out} N out of its plane (in it {inside} N)");
    assert_eq!(w.faults(), 0);
}

/// The same linkage turned to face along x, `off` radians past a quarter turn about the vertical: its hinges' axes
/// now lie nearly along world x, the first of the pin's three world-axis linear rows, so that row comes nearly
/// dependent before the rows in the plane. Factorised in the rows' order, it was kept with a pivot of the squared
/// sine of `off` and its rounding-sized error became a displacement or an impulse a hundred thousand times larger:
/// the round 8 crane's wheel stations, their struts' pins about x, flew hundreds of metres in one step (#61). With
/// the most independent rows factorised first, the dependent combination is what is left and is dropped whatever
/// the rows' basis. Each turn from 1 to 20 mrad: the pin carries under a thousandth of its in-plane load out of its
/// plane, and nothing faults.
#[test]
fn a_planar_linkage_along_x_carries_no_load_out_of_its_plane() {
    use kn_units::{NewtonSecondsPerMeter, Newtons};
    for off in [1e-3, 3e-3, 2e-2] {
        let about = kn_math::DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2 + off);
        let (mut w, slider, _) =
            boom_on_a_cylinder_turned(Some([Meters::new(0.0), Meters::new(0.4)]), 0.0, true, about);
        let pin = JointId(3);
        assert!(w.is_loop(pin));
        let (mut out, mut inside) = (0.0_f64, 0.0_f64);
        for _ in 0..240 {
            let damping = NewtonSecondsPerMeter::new(19_000.0);
            w.set_joint_drive(slider, Drive::Force { force: Newtons::new(-40_000.0), damping });
            sixtieth(&mut w);
            let f = w.joint_load(pin).unwrap().force;
            out = out.max(f.x.abs());
            inside = inside.max(DVec3::new(0.0, f.y, f.z).length());
        }
        assert!(inside > 1e3 && inside < 1e6, "{off}: the pin carried {inside} N in its plane");
        assert!(out < 1e-3 * inside, "{off}: the pin carried {out} N out of its plane (in it {inside} N)");
        assert_eq!(w.faults(), 0, "{off}");
    }
}

/// The result does not depend on the number of threads: 1,200 boxes tipped onto the ground (enough constraints
/// for the packed solver to share its passes out), stepped on one thread, on four and on every core, end bit for
/// bit the same in everything the world carries ([`World::write_state`]: kept impulses and sleep flags too).
#[test]
fn one_thread_and_many_give_the_same_bits() {
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).build().unwrap();
        pool.install(|| {
            let mut w = World::default();
            ground(&mut w);
            let bodies: Vec<BodyId> = (0..1_200)
                .map(|k| {
                    let (i, j) = (f64::from(k % 40), f64::from(k / 40));
                    let tilt = kn_math::DQuat::from_rotation_z(0.02 * (i - j));
                    let pose = Pose { position: DVec3::new(1.1 * i, 0.52, 1.1 * j), rotation: tilt };
                    w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::WOOD, pose)).unwrap()
                })
                .collect();
            for _ in 0..30 {
                sixtieth(&mut w);
            }
            let mut state = String::new();
            w.write_state(&mut state).unwrap();
            let positions: Vec<u64> =
                bodies.iter().flat_map(|b| w.pose(*b).unwrap().position.to_array().map(f64::to_bits)).collect();
            (positions, state)
        })
    };
    let one = run(1);
    assert_eq!(one, run(4));
    assert_eq!(one, run(std::thread::available_parallelism().map_or(8, usize::from)));
}

/// A column of three 1 m wooden boxes placed on the ground is in static equilibrium (each face carries the weight
/// above it; Meriam & Kraige, *Statics*, chapter 3): it must come to rest, and so sleep (still for 0.5 s) within
/// 1.5 s. With one biased pass a substep the four corners' leftover turning became a sway that never died
/// (issue #15).
#[test]
fn a_column_of_three_boxes_comes_to_rest_and_sleeps() {
    let mut w = World::default();
    ground(&mut w);
    for k in 0..3 {
        let at = DVec3::new(0.0, 0.5 + f64::from(k), 0.0);
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(1.0)), Material::WOOD, Pose::at(at))).unwrap();
    }
    for _ in 0..90 {
        sixtieth(&mut w);
    }
    assert_eq!(w.counts().1, 0, "the column is still moving after 1.5 s");
}

/// The physics lab's pile in small: four layers of 0.4 m crates 4 cm apart, placed 2 cm above each other, is in
/// static equilibrium once landed, each column apart from its neighbours: it must come to rest and sleep within
/// 2 s. It never slept (issue #16): parry swapped the reference face of a resting face as the crate tilted by
/// microradians and every corner lost its kept impulse, so the columns rocked; and the speculative points across
/// the gaps, which never pushed, made the grid one island that slept only when every crate was still at once.
#[test]
fn a_grid_of_crates_a_few_centimetres_apart_comes_to_rest_and_sleeps() {
    let mut w = World::default();
    ground(&mut w);
    for k in 0..4 {
        for i in 0..4 {
            for j in 0..4 {
                let at = DVec3::new(0.44 * f64::from(i), 0.21 + 0.42 * f64::from(k), 0.44 * f64::from(j));
                w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), Material::WOOD, Pose::at(at))).unwrap();
            }
        }
    }
    for _ in 0..120 {
        sixtieth(&mut w);
    }
    assert_eq!(w.counts().1, 0, "the crates are still moving after 2 s");
}

/// A 1 m wooden box sliding at 3 m/s on concrete stops after `v² / (2 μ g)` (Coulomb friction; Meriam & Kraige,
/// *Dynamics*, section 3/4), with `μ = √(0.4 × 0.6)` the materials' combined coefficient: 0.937 m. Tolerance 2 %
/// (the substep's lag in the first contact is `v h`, 1.3 %).
#[test]
fn a_sliding_box_stops_at_v_squared_over_two_mu_g() {
    let mut w = World::default();
    ground(&mut w);
    let mut desc =
        BodyDesc::dynamic(Shape::cuboid(DVec3::splat(1.0)), Material::WOOD, Pose::at(DVec3::new(0.0, 0.5, 0.0)));
    desc.velocity = DVec3::new(3.0, 0.0, 0.0);
    let body = w.add_body(&desc).unwrap();
    for _ in 0..90 {
        sixtieth(&mut w);
    }
    let mu = (Material::WOOD.friction * Material::CONCRETE.friction).sqrt();
    let expected = 9.0 / (2.0 * mu * 9.806_65);
    let x = w.pose(body).unwrap().position.x;
    assert!((x - expected).abs() < 0.02 * expected, "stopped at {x} m, expected {expected} m");
    assert!(w.velocity(body).unwrap().0.length() < 1e-3, "still moving");
}

/// A 1 m box on a 20° slope, both surfaces of friction 0.6, released at rest touching it, through the packed solver
/// alone (`welded` false) or, with a small block welded on top so that it is a tree of two links, through the general
/// solver, for 10 s: how far it slid along the slope and how far it moved along its normal (out of it positive).
fn creep_on_a_slope(welded: bool) -> (f64, f64) {
    let mut w = World::default();
    let tilt = kn_math::DQuat::from_rotation_z(20_f64.to_radians());
    let grip = Material { friction: 0.6, ..Material::WOOD };
    let slab = Pose { position: DVec3::ZERO, rotation: tilt };
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(10.0, 1.0, 10.0)), grip, slab)).unwrap();
    let start = tilt * DVec3::Y;
    let body = w
        .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(1.0)), grip, Pose { position: start, rotation: tilt }))
        .unwrap();
    if welded {
        let at = Pose { position: start + tilt * DVec3::new(0.0, 0.6, 0.0), rotation: tilt };
        let block = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.2)), grip, at)).unwrap();
        let weld = JointDesc::new(JointKind::Fixed, DVec3::new(0.0, 0.6, 0.0), DVec3::ZERO, DVec3::X);
        w.add_joint(body, block, &weld).unwrap();
    }
    for _ in 0..600 {
        sixtieth(&mut w);
    }
    let moved = w.pose(body).unwrap().position - start;
    let normal = tilt * DVec3::Y;
    ((moved - normal * moved.dot(normal)).length(), moved.dot(normal))
}

/// `tan 20° = 0.364 < 0.6`, so static friction holds the box (Coulomb; Meriam & Kraige, *Statics*, section 6/3): it
/// slides at most 1 mm along the slope in 10 s, whichever solver steps it (measured: 0.18 mm packed, 8 µm general),
/// where friction on the velocity alone let it creep by the exact integration's `½ g h² sin θ` a substep. Along its
/// normal it settles into the slab no deeper than the contact's own compliance allows: a soft contact is a spring
/// of natural frequency `ω` (`CONTACT_HERTZ`, 30 Hz), whose static deflection under the normal part of gravity is
/// `g cos θ / ω²`, 0.259 mm (measured: 0.169 mm packed, 14 µm out general), and no more than that out of it. The two
/// were one 1 mm bound on the whole displacement, which read the settling as creep (#79, the parent's decision in
/// decisions §30).
#[test]
fn a_box_on_a_20_degree_slope_with_friction_0_6_stays_put_for_10_s() {
    let omega = core::f64::consts::TAU * 30.0;
    let deflection = 9.806_65 * 20_f64.to_radians().cos() / (omega * omega);
    for welded in [false, true] {
        let (along, normal) = creep_on_a_slope(welded);
        assert!(along < 1e-3, "welded {welded}: slid {along} m in 10 s");
        assert!(normal.abs() <= deflection, "welded {welded}: moved {normal} m along its normal");
    }
}

/// A 1 m wooden box on a concrete slab tilted 20° holds still: static friction holds while `tan θ` (0.364) is below
/// `μ` (0.49; Meriam & Kraige, *Statics*, section 6/3). Placed touching, in 2.5 s it may slide at most 1 mm along the
/// slope (measured 0.18 mm) and settle along its normal no more than the contact's static deflection (0.17 mm against
/// 0.259); friction on the velocity alone let it creep by the exact integration's `½ g h² sin θ` a substep. At 74 % of
/// its friction it crept 1.09 mm with the patch's friction exact (#79): one sweep of the relaxing pass left its face's
/// rocking mode at 9.4 mrad/s (`lone/solve.rs`, `SETTLED`).
#[test]
fn a_box_on_a_gentle_incline_holds_still() {
    let mut w = World::default();
    let tilt = kn_math::DQuat::from_rotation_z(20_f64.to_radians());
    let slab = Pose { position: DVec3::ZERO, rotation: tilt };
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(10.0, 1.0, 10.0)), Material::CONCRETE, slab)).unwrap();
    let start = tilt * DVec3::Y;
    let body = w
        .add_body(&BodyDesc::dynamic(
            Shape::cuboid(DVec3::splat(1.0)),
            Material::WOOD,
            Pose { position: start, rotation: tilt },
        ))
        .unwrap();
    for _ in 0..150 {
        sixtieth(&mut w);
    }
    let moved = w.pose(body).unwrap().position - start;
    let normal = tilt * DVec3::Y;
    let (along, out) = ((moved - normal * moved.dot(normal)).length(), moved.dot(normal));
    let omega = core::f64::consts::TAU * 30.0;
    let deflection = 9.806_65 * 20_f64.to_radians().cos() / (omega * omega);
    assert!(along < 1e-3, "slid {along} m in 2.5 s");
    assert!(out.abs() <= deflection, "moved {out} m along its normal");
}

/// Issue #60: a steel member (240 × 80 × 80 mm, 12.06 kg) knocked off scene G's collapse falls at 17 m/s spinning
/// at 103 rad/s and strikes the ground. A strike cannot add energy: its kinetic plus potential energy, 2,108 J
/// before, may only fall. Each contact row predicted its anchor's motion over the substep as `h J v` plus the free
/// motion's drift to first order in the rotation, which leaves out the anchor's swing round the centre,
/// `½ Δθ × (Δθ × r)`; spun up by the strike to 0.9 rad a substep, the rows pushed against motion the corners would
/// not make, spun the member up further and left it at 441 rad/s with 6.4 kJ. Taken whole, the strike leaves it at
/// most at its start energy (tolerance 1 J). At 12 or more substeps a step the old rows held too.
#[test]
fn a_spinning_member_striking_the_ground_gains_no_energy() {
    let mut w = World::default();
    ground(&mut w);
    let rot = kn_math::DQuat::from_xyzw(
        -0.555_049_402_814_801_3,
        -0.318_805_810_224_496_9,
        0.513_210_283_856_135_1,
        -0.571_750_138_037_884_4,
    );
    let size = DVec3::new(0.24, 0.08, 0.08);
    let mut desc = BodyDesc::dynamic(
        Shape::cuboid(size),
        Material::STEEL,
        Pose {
            position: DVec3::new(0.643_740_133_823_503, 0.611_681_423_761_308_9, -6.301_593_324_902_13),
            rotation: rot,
        },
    );
    desc.velocity = DVec3::new(2.440_549_956_538_762_3, -16.763_002_270_787_734, -0.896_648_059_973_528_3);
    desc.angular_velocity = DVec3::new(-49.656_992_006_072_54, 55.202_238_500_984_855, -71.890_844_599_109_95);
    let body = w.add_body(&desc).unwrap();
    let m = Material::STEEL.density.value() * size.x * size.y * size.z;
    let inertia = DVec3::new(
        m * (size.y * size.y + size.z * size.z) / 12.0,
        m * (size.x * size.x + size.z * size.z) / 12.0,
        m * (size.x * size.x + size.y * size.y) / 12.0,
    );
    let energy = |v: DVec3, w_body: DVec3, y: f64| {
        0.5 * m * v.length_squared() + 0.5 * (inertia * w_body * w_body).element_sum() + m * 9.806_65 * y
    };
    let before = energy(desc.velocity, rot.inverse() * desc.angular_velocity, desc.pose.position.y);
    let (mut most, mut change, mut lowest) = (before, 0.0_f64, f64::INFINITY);
    for _ in 0..15 {
        sixtieth(&mut w);
        let p = w.pose(body).unwrap();
        let (v, om) = w.velocity(body).unwrap();
        most = most.max(energy(v, p.rotation.inverse() * om, p.position.y));
        change = change.max((v - desc.velocity).length());
        lowest = lowest.min(p.position.y);
    }
    // It did strike (the review of round 8: the test passed whether or not it hit the ground) and did not pass through.
    assert!(change > 1.0 && lowest >= 0.0, "no strike: its velocity changed {change} m/s, lowest at {lowest} m");
    assert!(most <= before + 1.0, "{before:.1} J before the strike, {most:.1} J after");
}
