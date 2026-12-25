//! Bodies at rest: they fall asleep, and stay where they lie when woken.

use super::sixtieth;
use kn_math::DVec3;

use super::ground;
use crate::{BodyDesc, JointKind, Material, Pose, Shape, World};

/// Two of scene G's members (240 × 80 × 80 mm steel) lying on the ground, the upper across the lower or along it, are
/// in static equilibrium: they must come to rest and sleep within 2.5 s. They never slept, nor did scene G's pile of
/// fallen members (1,730 bodies awake for the last 18 s of a 24 s run): the solver leaves a resting stack about
/// `g h / 3` of downward speed and a slow rock, 0.05 rad/s, which the sleep test read as a speed in m/s; the corners
/// of an 80 mm member turning at that rate move 6 mm/s, under the sleep speed.
#[test]
fn two_small_members_lying_crossed_come_to_rest_and_sleep() {
    for angle in [0.0, 1.0] {
        let mut w = World::default();
        ground(&mut w);
        let size = DVec3::new(0.24, 0.08, 0.08);
        let lower = Pose::at(DVec3::new(0.0, 0.041, 0.0));
        let upper = Pose::new(DVec3::new(0.0, 0.123, 0.0), kn_math::DQuat::from_rotation_y(angle));
        let members = [lower, upper]
            .map(|pose| w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, pose)).unwrap());
        for _ in 0..150 {
            sixtieth(&mut w);
        }
        assert_eq!(w.counts().1, 0, "crossed at {angle} rad: still awake after 2.5 s");
        for (b, want) in members.into_iter().zip([0.04, 0.12]) {
            let at = w.pose(b).unwrap().position;
            assert!((at - DVec3::Y * want).length() < 3e-3, "crossed at {angle} rad: {b:?} lies at {at}");
        }
    }
}

/// A member asleep on the ground, woken by a block falling onto it, stays on the ground: its contact with the ground
/// is kept while it sleeps, so it holds in the step it wakes. A sleeping body was paired only with an awake one: the
/// member had no contact with the ground in the step it woke and fell freely for it, `g h` = 0.163 m/s, 1.4 mm into
/// the ground, and in scene G the jolt woke its neighbours to do the same, so the fallen pile never stayed asleep
/// (issue #69).
#[test]
fn a_sleeping_member_woken_by_a_falling_block_keeps_its_place() {
    let mut w = World::default();
    ground(&mut w);
    let size = DVec3::new(0.24, 0.08, 0.08);
    let member = w
        .add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(DVec3::new(0.0, 0.041, 0.0))))
        .unwrap();
    for _ in 0..120 {
        sixtieth(&mut w);
    }
    assert_eq!(w.counts().1, 0, "the member did not fall asleep");
    let rest = w.pose(member).unwrap().position.y;
    let block =
        BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::at(DVec3::new(0.0, 0.2, 0.0)));
    w.add_body(&block).unwrap();
    let mut woken = false;
    for _ in 0..20 {
        sixtieth(&mut w);
        woken |= w.counts().1 == 2;
        let (y, vy) = (w.pose(member).unwrap().position.y, w.velocity(member).unwrap().0.y);
        assert!((y - rest).abs() < 1e-4 && vy.abs() < 0.02, "the member moved {} m at {vy} m/s", y - rest);
    }
    assert!(woken, "the block never woke the member");
}

/// Two members asleep one across the other on the ground, woken by a block falling onto the upper one, keep their
/// places: the contact between the two sleepers, and the lower one's with the ground, are kept while they sleep and
/// wake with their impulses. Found again only once woken (issue #69), the woken member was solved against its
/// sleeping neighbour as against a wall, and a fuzzed pile's light box, woken a step later with the impulse a heavy
/// one had pressed into it, left at 1,900 m/s. The bound on speed is the sleep speed, a third of the free fall's
/// `g h`: the block's strike presses the stack at about 0.02 m/s, and a resting stack then reads the soft step's
/// residual of about `g h / 3` at the substep (0.013 m/s) while it moves under a micrometre a step.
#[test]
fn a_sleeping_stack_woken_from_above_keeps_its_places() {
    let mut w = World::default();
    ground(&mut w);
    let size = DVec3::new(0.24, 0.08, 0.08);
    let lower = w
        .add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(DVec3::new(0.0, 0.041, 0.0))))
        .unwrap();
    let turned = Pose::new(DVec3::new(0.0, 0.123, 0.0), kn_math::DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2));
    let upper = w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, turned)).unwrap();
    for _ in 0..180 {
        sixtieth(&mut w);
    }
    assert_eq!(w.counts().1, 0, "the stack did not fall asleep");
    let rest = [lower, upper].map(|b| w.pose(b).unwrap().position.y);
    let block =
        BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::at(DVec3::new(0.0, 0.3, 0.0)));
    w.add_body(&block).unwrap();
    let mut woken = false;
    for _ in 0..20 {
        sixtieth(&mut w);
        woken |= w.counts().1 == 3;
        for (b, y0) in [lower, upper].into_iter().zip(rest) {
            let (y, vy) = (w.pose(b).unwrap().position.y, w.velocity(b).unwrap().0.y);
            assert!((y - y0).abs() < 1e-4 && vy.abs() < 0.05, "{b:?} moved {} m at {vy} m/s", y - y0);
        }
    }
    assert!(woken, "the block never woke the stack");
}

/// A 63 kg steel block resting on a 3 kg steel plate on the ground stands on it as its load says (#67). Each of the
/// two contacts holds the block's weight on rows whose effective mass is about the plate's, so at the soft contact's
/// 30 Hz each sags `F / (m ω²)`: 646 N / (3.1 kg × (2π × 30 Hz)²) = 5.8 mm, 11.6 mm in all (10.0 mm read). The plate
/// carries 21 of its weights, so its step is split three ways with its contacts three times stiffer (decisions §125),
/// a ninth of that, 1.3 mm: read within twice that, at rest.
#[test]
fn a_heavy_block_on_a_light_plate_stands_as_its_load_says() {
    let mut w = World::default();
    ground(&mut w);
    let thin = Shape::cuboid(DVec3::new(0.2, 0.01, 0.2));
    let plate = w.add_body(&BodyDesc::dynamic(thin, Material::STEEL, Pose::at(DVec3::new(0.0, 0.005, 0.0)))).unwrap();
    let cube = Shape::cuboid(DVec3::splat(0.2));
    let block = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(0.0, 0.11, 0.0)))).unwrap();
    for _ in 0..120 {
        sixtieth(&mut w);
    }
    let sag = 0.11 - w.pose(block).unwrap().position.y;
    assert!(sag > 0.0 && sag < 2.0 * 1.3e-3, "the block sank {} mm", sag * 1e3);
    for b in [plate, block] {
        let (v, omega) = w.velocity(b).unwrap();
        assert!(v.length() + omega.length() * 0.1 < 1e-3, "{b:?} moving at {} m/s", v.length());
    }
}

/// A light box asleep under a heavy plank laid on it at rest, woken from outside (a force applied to it) before the
/// step, does not start from the impulse the plank built against it while it slept (the round 11 review, finding 1):
/// the plank met the box slower than any wake, so no island joined them and it was solved against the sleeping box as
/// against a wall. Woken by the step's own wake, that impulse was dropped; woken by `apply_force` before the step,
/// the step's snapshot of who slept read the box as awake, and it kept it.
#[test]
fn a_light_box_woken_from_outside_under_a_plank_is_not_flung() {
    let mut w = World::default();
    ground(&mut w);
    let foam = Material { density: kn_units::KilogramsPerCubicMeter::new(2.0), ..Material::WOOD };
    let small = Shape::cuboid(DVec3::new(0.1, 0.065, 0.1));
    let light = w.add_body(&BodyDesc::dynamic(small, foam, Pose::at(DVec3::new(0.0, 0.0325, 0.0)))).unwrap();
    for _ in 0..120 {
        sixtieth(&mut w);
    }
    assert!(w.is_asleep(light), "the light box did not fall asleep");
    let y = w.pose(light).unwrap().position.y + 0.0325;
    // A 785 kg steel plank laid at rest from the box's top to the ground, touching both.
    let plank = Shape::cuboid(DVec3::new(1.0, 0.1, 1.0));
    let tilt = (y / 0.95).asin();
    let centre = DVec3::new(0.45, y / 2.0, 0.0) + kn_math::DQuat::from_rotation_z(-tilt) * DVec3::new(0.0, 0.05, 0.0);
    w.add_body(&BodyDesc::dynamic(plank, Material::STEEL, Pose::new(centre, kn_math::DQuat::from_rotation_z(-tilt))))
        .unwrap();
    sixtieth(&mut w);
    w.apply_force(light, DVec3::new(1e-3, 0.0, 0.0), w.pose(light).unwrap().position);
    let mut fastest: f64 = 0.0;
    for _ in 0..30 {
        sixtieth(&mut w);
        fastest = fastest.max(w.velocity(light).unwrap().0.length());
    }
    assert!(fastest < 5.0, "the light box was flung at {fastest} m/s");
}

/// The same light box, hinged to a second one beside it (a sleeping two-link tree), the plank laid on it, and then
/// its parent removed (`World::remove_body`): the box, cut off as a new tree, does not start from the impulse the
/// plank built against it while it slept (the round 11b review, finding 4). The new tree's index was past the step's
/// record of who slept, so it read as neither woken nor awake, and kept its wall impulses: the box was thrown 5.2 m in
/// one step, by its positions' correction, and lay asleep there, its speed read as nothing. It moves no more than 5 cm.
#[test]
fn a_light_box_split_from_a_sleeping_tree_under_a_plank_is_not_flung() {
    let mut w = World::default();
    ground(&mut w);
    let foam = Material { density: kn_units::KilogramsPerCubicMeter::new(2.0), ..Material::WOOD };
    let small = Shape::cuboid(DVec3::new(0.1, 0.065, 0.1));
    let parent = w.add_body(&BodyDesc::dynamic(small, foam, Pose::at(DVec3::new(-0.2, 0.0325, 0.0)))).unwrap();
    let light = w.add_body(&BodyDesc::dynamic(small, foam, Pose::at(DVec3::new(0.0, 0.0325, 0.0)))).unwrap();
    let hinge = JointKind::Hinge { limits: None };
    let joint = super::joint_here(&w, hinge, parent, light, DVec3::new(-0.1, 0.0325, 0.0), DVec3::Z);
    w.add_joint(parent, light, &joint).unwrap();
    for _ in 0..120 {
        sixtieth(&mut w);
    }
    assert!(w.is_asleep(light), "the light box did not fall asleep");
    let y = w.pose(light).unwrap().position.y + 0.0325;
    let plank = Shape::cuboid(DVec3::new(1.0, 0.1, 1.0));
    let tilt = (y / 0.95).asin();
    let centre = DVec3::new(0.45, y / 2.0, 0.0) + kn_math::DQuat::from_rotation_z(-tilt) * DVec3::new(0.0, 0.05, 0.0);
    w.add_body(&BodyDesc::dynamic(plank, Material::STEEL, Pose::new(centre, kn_math::DQuat::from_rotation_z(-tilt))))
        .unwrap();
    sixtieth(&mut w);
    assert!(w.remove_body(parent));
    let start = w.pose(light).unwrap().position;
    let (mut fastest, mut farthest): (f64, f64) = (0.0, 0.0);
    for _ in 0..30 {
        sixtieth(&mut w);
        fastest = fastest.max(w.velocity(light).unwrap().0.length());
        farthest = farthest.max((w.pose(light).unwrap().position - start).length());
    }
    assert!(fastest < 5.0 && farthest < 0.05, "the light box was flung at {fastest} m/s, {farthest} m");
}

/// The same light box asleep under the plank, then grafted by a hinge into an awake tree beside it
/// (`World::add_joint`): it does not start from the impulse the plank built against it while it slept (the round 12
/// review, finding 5). Its links moved into a tree that read as awake when the last step was solved, so its contacts
/// with the awake plank read as awake against awake, and kept the plank's weight as their warm start. It moves no
/// more than 5 cm.
#[test]
fn a_light_box_grafted_from_sleep_under_a_plank_is_not_flung() {
    let mut w = World::default();
    ground(&mut w);
    let foam = Material { density: kn_units::KilogramsPerCubicMeter::new(2.0), ..Material::WOOD };
    let small = Shape::cuboid(DVec3::new(0.1, 0.065, 0.1));
    let light = w.add_body(&BodyDesc::dynamic(small, foam, Pose::at(DVec3::new(0.0, 0.0325, 0.0)))).unwrap();
    for _ in 0..120 {
        sixtieth(&mut w);
    }
    assert!(w.is_asleep(light), "the light box did not fall asleep");
    let y = w.pose(light).unwrap().position.y + 0.0325;
    let plank = Shape::cuboid(DVec3::new(1.0, 0.1, 1.0));
    let tilt = (y / 0.95).asin();
    let centre = DVec3::new(0.45, y / 2.0, 0.0) + kn_math::DQuat::from_rotation_z(-tilt) * DVec3::new(0.0, 0.05, 0.0);
    w.add_body(&BodyDesc::dynamic(plank, Material::STEEL, Pose::new(centre, kn_math::DQuat::from_rotation_z(-tilt))))
        .unwrap();
    // An awake box beside it, on the ground.
    let beside = w.add_body(&BodyDesc::dynamic(small, foam, Pose::at(DVec3::new(-0.2, 0.0325, 0.0)))).unwrap();
    // One step: the plank, slower than any wake, has built its weight against the sleeping box.
    w.step();
    assert!(w.is_asleep(light) && !w.is_asleep(beside));
    let hinge = JointKind::Hinge { limits: None };
    let joint = super::joint_here(&w, hinge, beside, light, DVec3::new(-0.1, 0.0325, 0.0), DVec3::Z);
    w.add_joint(beside, light, &joint).unwrap();
    let start = w.pose(light).unwrap().position;
    let (mut fastest, mut farthest): (f64, f64) = (0.0, 0.0);
    for _ in 0..30 {
        sixtieth(&mut w);
        fastest = fastest.max(w.velocity(light).unwrap().0.length());
        farthest = farthest.max((w.pose(light).unwrap().position - start).length());
    }
    assert!(fastest < 5.0 && farthest < 0.05, "the light box was flung at {fastest} m/s, {farthest} m");
}

/// A 1 m steel rod 5 mm square welded end-on to the middle of a face of a 100 mm steel cube (40 to 1 in mass), in no
/// gravity, spinning at 0.2 rad/s about z through their common centre, 13.4 mm from the cube's (round 13 review,
/// finding 9). The rod's centre moves at 0.107 m/s, over the sleep speed, so the two stay awake and keep their spin
/// (to 1e-9) for 0.6 s, merged into one composite link or not. The composite's reach, read from its inertia as a
/// cuboid's (0.187 m), cannot bound a light rider far out: it read 0.037 m/s and fell asleep at 0.5 s.
#[test]
fn a_composite_with_a_light_rider_far_out_stays_awake() {
    for composites in [true, false] {
        let mut w = World::new(crate::Settings { gravity: DVec3::ZERO, ..crate::Settings::default() });
        w.set_composites(composites);
        let cube_at = DVec3::new(0.0, 2.0, 0.0);
        let rod_at = cube_at + DVec3::X * 0.55;
        let (m_cube, m_rod) = (7850.0 * 1e-3, 7850.0 * 0.005 * 0.005);
        let centre = (cube_at * m_cube + rod_at * m_rod) / (m_cube + m_rod);
        let spin = DVec3::Z * 0.2;
        let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(cube_at));
        desc.angular_velocity = spin;
        desc.velocity = spin.cross(cube_at - centre);
        let cube = w.add_body(&desc).unwrap();
        desc.shape = Shape::cuboid(DVec3::new(1.0, 0.005, 0.005));
        desc.pose = Pose::at(rod_at);
        desc.velocity = spin.cross(rod_at - centre);
        let rod = w.add_body(&desc).unwrap();
        let d = super::joint_here(&w, crate::JointKind::Fixed, cube, rod, cube_at + DVec3::X * 0.05, DVec3::X);
        w.add_joint(cube, rod, &d).unwrap();
        for _ in 0..144 {
            w.step();
        }
        let turning = w.velocity(rod).unwrap().1.z;
        assert!(!w.is_asleep(rod), "composites {composites}: asleep");
        assert!((turning - 0.2).abs() < 1e-9, "composites {composites}: turns at {turning} rad/s");
    }
}

/// Contacts found every fourth step, in no gravity: a box at rest, and a distant fixed block added every step for 130
/// steps, each an edit and so an early search (round 13 review, finding 10). The sleep update ran only at a detection
/// span's last step, which the searches kept from coming: the box stayed awake, and then the next update credited
/// all the time since to whatever was there. The box falls asleep on schedule, within half a second and a span of
/// its start; a body added after, moving at 0.04 m/s (under the sleep speed), is still awake and moving four steps on.
#[test]
fn early_searches_neither_postpone_sleep_nor_credit_it_to_new_bodies() {
    let mut w = World::new(crate::Settings { gravity: DVec3::ZERO, detect_steps: 4, ..crate::Settings::default() });
    let cube = Shape::cuboid(DVec3::splat(0.2));
    let boxed = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::Y * 2.0))).unwrap();
    let mut asleep_at = None;
    for k in 0..130_u32 {
        let at = DVec3::new(50.0 + f64::from(k), 2.0, 0.0);
        w.add_body(&BodyDesc::fixed(cube, Material::STEEL, Pose::at(at))).unwrap();
        w.step();
        if asleep_at.is_none() && w.is_asleep(boxed) {
            asleep_at = Some(k + 1);
        }
    }
    let steps = asleep_at.expect("the box never fell asleep");
    assert!(steps <= 120 + 4, "the box fell asleep after {steps} steps");
    let mut desc = BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(-20.0, 2.0, 0.0)));
    desc.velocity = DVec3::X * 0.04;
    let new = w.add_body(&desc).unwrap();
    for _ in 0..4 {
        w.step();
    }
    assert!(!w.is_asleep(new), "the new body was put to sleep in its first four steps");
    assert!((w.velocity(new).unwrap().0.x - 0.04).abs() < 1e-12);
}

/// A 0.2 m steel box settled asleep on a fixed floor of its own, and a welded bracket of two such boxes asleep on
/// another; each floor is removed (round 13 review, finding 11). Its contacts went with it and nothing woke the
/// sleepers, which hung in the air. Each wakes at once and falls freely, `½ g t²` (0.306 m in 0.25 s, to 1 mm), with
/// contacts found every step and every fourth.
#[test]
fn removing_a_sleepers_support_wakes_it() {
    for every in [1, 4] {
        let mut w = World::new(crate::Settings { detect_steps: every, ..crate::Settings::default() });
        let floor = |w: &mut World, x: f64| {
            let shape = Shape::cuboid(DVec3::new(1.0, 0.2, 1.0));
            w.add_body(&BodyDesc::fixed(shape, Material::STEEL, Pose::at(DVec3::new(x, 1.0, 0.0)))).unwrap()
        };
        let (lone_floor, bracket_floor) = (floor(&mut w, 0.0), floor(&mut w, 5.0));
        let cube = Shape::cuboid(DVec3::splat(0.2));
        let boxed = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(0.0, 1.2, 0.0)))).unwrap();
        let a = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(4.9, 1.2, 0.0)))).unwrap();
        let b = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(5.1, 1.2, 0.0)))).unwrap();
        let d = super::joint_here(&w, JointKind::Fixed, a, b, DVec3::new(5.0, 1.2, 0.0), DVec3::X);
        w.add_joint(a, b, &d).unwrap();
        for _ in 0..240 {
            w.step();
        }
        assert!(w.is_asleep(boxed) && w.is_asleep(a), "every {every}: not asleep after 1 s");
        let before = [boxed, a].map(|x| w.pose(x).unwrap().position.y);
        assert!(w.remove_body(lone_floor) && w.remove_body(bracket_floor));
        for _ in 0..60 {
            w.step();
        }
        let fell = [before[0] - w.pose(boxed).unwrap().position.y, before[1] - w.pose(a).unwrap().position.y];
        let expected = 0.5 * 9.806_65 * 0.25 * 0.25;
        for f in fell {
            assert!((f - expected).abs() < 1e-3, "every {every}: fell {f} m, expected {expected}");
        }
    }
}

/// The round 16 review, finding 5: a manifold of five to eight points is one constraint, settled whole. A 0.4 m steel
/// cube resting on a fixed one of its size, turned 0.6 rad about the vertical and set 60 mm off its centre, touches
/// it over a heptagon, every vertex kept. Split into a constraint of four points and one of the rest, each settled
/// once against the other's last impulses, the second reopened the first's points. After each step every point
/// closes at no more than the packed solver's settling speed, 0.1 mm/s, rounding aside.
#[test]
fn a_many_sided_manifold_settles_every_point() {
    let mut w = World::default();
    let size = DVec3::splat(0.4);
    w.add_body(&BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(DVec3::Y * 0.2))).unwrap();
    let turn = kn_math::DQuat::from_rotation_y(0.6);
    let at = DVec3::new(0.06, 0.6 - 1e-5, 0.02);
    let top = w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::new(at, turn))).unwrap();
    let mut most = 0;
    for step in 0..60 {
        w.step();
        let (pose, (v, om)) = (w.pose(top).unwrap(), w.velocity(top).unwrap());
        let points = w.contacts.points();
        most = most.max(points.len());
        for (i, p) in points.iter().enumerate() {
            // The normal runs from a to b: the top cube is b where it points up.
            let (local, n) = if p.normal.y > 0.0 { (p.local_b, p.normal) } else { (p.local_a, -p.normal) };
            let r = pose.rotation * local;
            let closing = -(v + om.cross(r)).dot(n);
            assert!(closing < 1e-4 + 1e-9, "step {step}, point {i} of {}: closing at {closing} m/s", points.len());
        }
    }
    assert!(most > 4, "the manifold kept {most} points");
}

/// A steel rotor (0.2 m across, 0.1 m long) on a frictionless hinge to a fixed post, in no gravity, coasting at
/// 60 turns a second with contacts found and sleep updated every fourth step (60 Hz): one whole turn between updates,
/// so its sleep window saw it where it started at each. It was put to sleep and stopped dead (round 21 review,
/// finding 4). Over 2 s it stays awake and keeps its speed to 1e-9.
#[test]
fn a_rotor_coasting_a_turn_an_update_does_not_sleep() {
    let mut w = World::new(crate::Settings { gravity: DVec3::ZERO, detect_steps: 4, ..crate::Settings::default() });
    let post =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y))).unwrap();
    let turn = kn_math::DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let shape = Shape::Cylinder { half_length: kn_units::Meters::new(0.05), radius: kn_units::Meters::new(0.1) };
    let spin = core::f64::consts::TAU * 60.0;
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(DVec3::new(0.0, 1.0, 0.2), turn));
    desc.angular_velocity = DVec3::Z * spin;
    let rotor = w.add_body(&desc).unwrap();
    w.ignore_contacts(post, rotor);
    let d = super::joint_here(&w, JointKind::Hinge { limits: None }, post, rotor, DVec3::new(0.0, 1.0, 0.2), DVec3::Z);
    w.add_joint(post, rotor, &d).unwrap();
    for _ in 0..480 {
        w.step();
        assert!(!w.is_asleep(rotor), "the coasting rotor fell asleep at step {}", w.steps());
    }
    let now = w.velocity(rotor).unwrap().1.z;
    assert!((now / spin - 1.0).abs() < 1e-9, "{now} rad/s, {spin} at the start");
}

/// The round 21 review, finding 10: a tree counting towards sleep (its still time above zero since the last sleep
/// update), set moving between updates (a knock from a third body mid-span: here its velocity set so), strikes a
/// sleeper. A toucher was read only with a still time of zero, so until the next update the sleeper was a wall and
/// the blow was lost. A 0.2 m steel box asleep on the ground, struck at 1 m/s by another of its size, wakes at once
/// and is pushed on, with contacts found every fourth step.
#[test]
fn a_knocked_tree_counting_towards_sleep_wakes_what_it_strikes() {
    for machine in [false, true] {
        knock_beside(machine);
    }
}

fn knock_beside(machine: bool) {
    let mut w = World::new(crate::Settings { detect_steps: 4, ..crate::Settings::default() });
    w.set_machine_solver(machine);
    ground(&mut w);
    let cube = Shape::cuboid(DVec3::splat(0.2));
    let still = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(0.0, 0.1, 0.0)))).unwrap();
    for _ in 0..240 {
        w.step();
    }
    assert!(w.is_asleep(still));
    let mover = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(-0.2005, 0.1, 0.0)))).unwrap();
    for _ in 0..8 {
        w.step();
    }
    let t = w.tree_of(mover.0).unwrap();
    assert!(!w.is_asleep(mover) && w.trees[t].still_time > 0.0, "the striker is not counting towards sleep");
    let x0 = w.pose(still).unwrap().position.x;
    // Knocked: moving at 1 m/s towards the sleeper, its still time as the last update left it.
    let tree = &mut w.trees[t];
    tree.root_v = DVec3::X;
    tree.root_sv = kn_body::Sv::new(DVec3::ZERO, DVec3::X);
    tree.links[0].v = kn_body::Sv::new(DVec3::ZERO, DVec3::X);
    w.lone.resident = false;
    for _ in 0..8 {
        w.step();
    }
    let moved = w.pose(still).unwrap().position.x - x0;
    assert!(
        !w.is_asleep(still) && moved > 1e-3,
        "the struck box stayed asleep ({}), moved {moved} m",
        w.is_asleep(still)
    );
}

/// One of scene G's members (240 × 80 × 80 mm steel, 12 kg) lying on the ground and pressed at its centre by a
/// steady force far above its weight holds its place (#67). Steel on a rigid floor under 5 kN deflects by micrometres
/// (a flat punch, Johnson, *Contact Mechanics*, 1985, eq. 3.45: about 1e10 N/m for this face); a contact whose
/// stiffness is set by the member's own mass and a fixed frequency instead pressed it 7.6 mm deep. The force is
/// applied every step: applied once a sixtieth, it pressed for one step in four at 240 Hz and read 1.8 mm. The
/// member is to sink under the load no deeper than it sank under its own weight (0.18 mm): a step split five ways for
/// the load with its contacts five times stiffer (decisions §125) holds it at 0.13 mm.
#[test]
fn a_member_pressed_by_five_kilonewtons_holds_its_place() {
    let mut w = World::default();
    ground(&mut w);
    let size = DVec3::new(0.24, 0.08, 0.08);
    let member = w
        .add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(DVec3::new(0.0, 0.04, 0.0))))
        .unwrap();
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    let rest = w.pose(member).unwrap().position.y;
    let (mut deepest, mut late) = (0.0_f64, 0.0_f64);
    let steps = (10.0 / w.settings().step.value()).round();
    let mut step = 0.0;
    while step < steps {
        let at = w.pose(member).unwrap().position;
        w.apply_force(member, DVec3::new(0.0, -5000.0, 0.0), at);
        w.step();
        let y = w.pose(member).unwrap().position.y;
        deepest = deepest.max(rest - y);
        if step >= steps / 2.0 {
            let (v, omega) = w.velocity(member).unwrap();
            late = late.max(v.length() + omega.length() * 0.12);
        }
        step += 1.0;
    }
    let own = 0.04 - rest;
    assert!(deepest < own, "pressed {} mm deep, {} mm under its own weight", deepest * 1e3, own * 1e3);
    assert!(late < 1e-3, "moving at {} mm/s", late * 1e3);
}
