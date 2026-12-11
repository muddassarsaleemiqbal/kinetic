//! Faults the core stress gate's scenes and its fuzzer found, each kept as the failing test that reproduced it.

use kn_math::{DQuat, DVec3};

use crate::{BodyDesc, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_units::Meters;

/// A joint's description at world point `at` with its x axis along world `axis`, from the bodies' poses now, as
/// a builder places joints.
fn desc_at(
    world: &World,
    kind: JointKind,
    parent: crate::BodyId,
    child: crate::BodyId,
    at: DVec3,
    axis: DVec3,
) -> JointDesc {
    let (pp, pc) = (world.pose(parent).unwrap(), world.pose(child).unwrap());
    let frame = DQuat::from_rotation_arc(DVec3::X, axis.normalize());
    let mut desc = JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = pp.inverse().transform_point(at);
    desc.frame_parent = pp.rotation.inverse() * frame;
    desc.anchor_child = pc.inverse().transform_point(at);
    desc.frame_child = pc.rotation.inverse() * frame;
    desc
}

/// A rope laid at 34° from a drum, 200 capsule links on ball joints, each joint placed from the bodies' poses as
/// the stress scene's builder places them. Every link's rotation must stay a unit quaternion: each grafted ball
/// joint stored the relative rotation of its frames unnormalised, so a link's pose carried its parent's rounding
/// squared, and at the 23rd link the frames no longer met (`FramesApart`).
#[test]
fn a_long_rope_laid_at_an_angle_keeps_unit_rotations() {
    let mut world = World::default();
    let drum_at = DVec3::new(0.0, 3.0, 0.0);
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let drum_shape = Shape::Cylinder { half_length: Meters::new(0.4), radius: Meters::new(0.35) };
    let ground = world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::IDENTITY)).unwrap();
    let drum = world.add_body(&BodyDesc::dynamic(drum_shape, Material::STEEL, Pose::new(drum_at, turn))).unwrap();
    let hinge = desc_at(&world, JointKind::Hinge { limits: None }, ground, drum, drum_at, DVec3::Z);
    world.add_joint(ground, drum, &hinge).unwrap();
    let dir = DVec3::new(0.825_335_614_909_678_3, 0.564_642_473_395_035_4, 0.0);
    let link_shape = Shape::Capsule { half_length: Meters::new(0.04), radius: Meters::new(0.02) };
    let mut prev = drum;
    let mut at = drum_at + DVec3::Y * 0.375;
    for k in 0..200 {
        let next = at + dir * 0.12;
        let pose = Pose::new((at + next) * 0.5, DQuat::from_rotation_arc(DVec3::X, dir));
        let link = world.add_body(&BodyDesc::dynamic(link_shape, Material::STEEL, pose)).unwrap();
        let ball = desc_at(&world, JointKind::Ball, prev, link, at, dir);
        assert!(world.add_joint(prev, link, &ball).is_ok(), "link {k}: the frames no longer meet");
        let norm = world.pose(link).unwrap().rotation.length();
        assert!((norm - 1.0).abs() < 1e-12, "link {k}: rotation's norm {norm}");
        prev = link;
        at = next;
    }
}

/// A concrete block of `size` (m; 576 kg at 1.0 × 0.4 × 0.6) hung by four slings of four 1 kg chain links from a
/// 59 kg hook (fixed, or itself hung on a ball joint), stepped for four seconds at `hz` with `substeps`. Returns the
/// most kinetic energy seen, the world's faults and the most substeps any step took.
fn slung_block(hook_fixed: bool, (hz, substeps): (u32, usize), size: DVec3) -> (f64, u64, usize) {
    let settings =
        crate::Settings { step: kn_units::Seconds::new(1.0 / f64::from(hz)), substeps, ..crate::Settings::default() };
    let mut world = World::new(settings);
    let ground = Shape::cuboid(DVec3::new(20.0, 0.5, 20.0));
    world.add_body(&BodyDesc::fixed(ground, Material::CONCRETE, Pose::at(DVec3::new(0.0, -0.5, 0.0)))).unwrap();
    let (load_top, under) = (DVec3::new(0.0, 1.8, 0.0), DVec3::new(0.0, 2.6, 0.0));
    let hook_pose = Pose::at(under + DVec3::Y * 0.25);
    let hook_shape = Shape::cuboid(DVec3::new(0.4, 0.5, 0.3));
    let hook = if hook_fixed {
        world.add_body(&BodyDesc::fixed(hook_shape, Material::STEEL, hook_pose)).unwrap()
    } else {
        let anchor_pose = Pose::at(under + DVec3::Y * 3.0);
        let anchor =
            world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, anchor_pose)).unwrap();
        let hook = world.add_body(&BodyDesc::dynamic(hook_shape, Material::STEEL, hook_pose)).unwrap();
        let at = under + DVec3::Y * 0.5;
        world.add_joint(anchor, hook, &desc_at(&world, JointKind::Ball, anchor, hook, at, DVec3::Y)).unwrap();
        hook
    };
    let load_pose = Pose::at(load_top - DVec3::Y * (size.y / 2.0));
    let load = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::CONCRETE, load_pose)).unwrap();
    for (x, z) in [(-0.9, -0.5), (0.9, -0.5), (0.9, 0.5), (-0.9, 0.5)] {
        let bottom = load_top + DVec3::new(x, 0.0, z);
        let top = under + DVec3::new(x * 0.1, 0.0, z * 0.1);
        let (mut prev, mut at) = (hook, top);
        for k in 1..=4 {
            let next = top + (bottom - top) * (f64::from(k) / 4.0);
            let shape = Shape::Capsule { half_length: Meters::new(0.08), radius: Meters::new(0.015) };
            let pose = Pose::new((at + next) * 0.5, DQuat::from_rotation_arc(DVec3::X, (next - at).normalize()));
            let link = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose)).unwrap();
            world.add_joint(prev, link, &desc_at(&world, JointKind::Ball, prev, link, at, next - at)).unwrap();
            (prev, at) = (link, next);
        }
        // The first sling brings the block into the tree; the other three close loops on it.
        world.add_joint(prev, load, &desc_at(&world, JointKind::Ball, prev, load, bottom, DVec3::Y)).unwrap();
    }
    let (mut most, mut split): (f64, usize) = (0.0, 0);
    for _ in 0..4 * hz {
        world.step();
        let e = world.kinetic_energy().value();
        most = if e.is_finite() { most.max(e) } else { f64::INFINITY };
        split = split.max(world.substeps_last());
    }
    (most, world.faults(), split)
}

/// A block hung at rest on four slings must stay at rest, at the set substeps: under 5.6 J for the 576 kg block, its
/// energy falling 1 mm, and under 45 J for the 4.6 t load of the stress gate's scene A.
///
/// It blew up three ways. The four slings' loop rows are dependent (their tensions can balance with no net load),
/// and the solver kept the last row, its pivot 1.6e-9 of its diagonal, so the impulses ran to 5e7 N·s along the
/// self-stress. The rows' blocks were kept through a step's substeps, wrong by a substep's motion. And the light
/// links swung for a whole substep as if slack under 1.4 kN, yanked back after it (the tension's geometric
/// stiffness left out), unstable below 720 Hz. The dependent rows are dropped by their own diagonals and the least
/// answer taken, blocks are formed every substep, and the loops' forces are held through the free motion.
///
/// The steps were then split while the loops' tension swung a link past a quarter radian a substep: 13 to 16
/// substeps a step (190 rad/s for the 576 kg block's slings, 690 rad/s for the 4.6 t load), where the joints' rates
/// need the set count, and scene A ran 10 to 13 substeps a step for it. The loops' armature (`kn-articulation`,
/// `stiff.rs`), set from their weight shares before the first step, slows the light links to what the set substeps
/// resolve: both loads hold within 12 mJ, unsplit.
#[test]
fn a_slung_load_holds_at_the_set_substeps() {
    for (size, limit) in [(DVec3::new(1.0, 0.4, 0.6), 5.6), (DVec3::new(2.0, 0.8, 1.2), 45.0)] {
        for (fixed, timing) in [(false, (240, 1)), (true, (240, 1)), (false, (60, 4)), (true, (60, 4))] {
            let (most, faults, split) = slung_block(fixed, timing, size);
            assert!(most < limit, "{size}, hook fixed {fixed}, {timing:?}: {most:.3e} J");
            assert_eq!(faults, 0, "{size}, hook fixed {fixed}, {timing:?}");
            assert_eq!(split, timing.1, "{size}, hook fixed {fixed}, {timing:?}: split into {split}");
        }
    }
}

/// A free chain of `links` steel links (12 cm, 2 cm radius, ball-jointed) laid straight across a fixed 0.45 m bar
/// and let go, or held at one end (`anchored`). Returns the most energy, kinetic and potential, gained over
/// `seconds` at 240 Hz, one substep a step.
fn chain_on_bar(links: u32, seconds: u32, anchored: bool) -> f64 {
    let settings =
        crate::Settings { step: kn_units::Seconds::new(1.0 / 240.0), substeps: 1, ..crate::Settings::default() };
    let mut world = World::new(settings);
    let along_z = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let bar = Shape::Capsule { half_length: Meters::new(0.5), radius: Meters::new(0.45) };
    world.add_body(&BodyDesc::fixed(bar, Material::STEEL, Pose::new(DVec3::new(0.0, 5.0, 0.0), along_z))).unwrap();
    let pitch = 0.12;
    let y = 5.0 + 0.45 + 0.021;
    let x0 = -pitch * f64::from(links) / 2.0;
    let mut prev: Option<(crate::BodyId, DVec3)> = None;
    if anchored {
        let post = Shape::cuboid(DVec3::splat(0.05));
        let a =
            world.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::new(x0 - 0.05, y, 0.0)))).unwrap();
        prev = Some((a, DVec3::new(x0, y, 0.0)));
    }
    let mut chain = Vec::new();
    for i in 0..links {
        let a = DVec3::new(x0 + pitch * f64::from(i), y, 0.0);
        let shape = Shape::Capsule { half_length: Meters::new((pitch - 0.04) / 2.0), radius: Meters::new(0.02) };
        let link =
            world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(a + DVec3::X * pitch / 2.0))).unwrap();
        if let Some((p, at)) = prev {
            world.add_joint(p, link, &desc_at(&world, JointKind::Ball, p, link, at, DVec3::X)).unwrap();
        }
        prev = Some((link, a + DVec3::X * pitch));
        chain.push(link);
    }
    let energy = |world: &World| -> f64 {
        let pe: f64 = chain
            .iter()
            .map(|&b| {
                let m = crate::MassProperties::of(&world.shape(b).unwrap(), &world.material(b).unwrap()).mass.value();
                m * 9.80665 * world.pose(b).unwrap().position.y
            })
            .sum();
        world.kinetic_energy().value() + pe
    };
    let e0 = energy(&world);
    let mut most = f64::NEG_INFINITY;
    for _ in 0..seconds * 240 {
        world.step();
        let gained = energy(&world) - e0;
        most = if gained.is_finite() { most.max(gained) } else { f64::INFINITY };
    }
    most
}

/// A chain sliding off a bar, its links' contacts pressed by its own tension, may lose energy to its contacts but
/// never gain it. A 60-link chain gained 1.9 kJ in 3 s, and its free twin 1 MJ, when the contacts' rows read the
/// free motion's end velocities through the substep start's lever arms and projected positions through its
/// response there; holding the contacts' forces through the free motion, solving at its end and keeping the links'
/// momenta through the position update, it loses energy, as a frictional chain does. Tolerance 0.01 J.
#[test]
fn a_chain_sliding_off_a_bar_keeps_its_energy() {
    for (links, anchored) in [(30, true), (60, true), (60, false)] {
        let gained = chain_on_bar(links, 3, anchored);
        assert!(gained < 0.01, "{links} links (anchored {anchored}) gained {gained} J");
    }
}

/// A pendulum of two 5.3 kg steel capsule links carrying a 50 t steel block on their end, laid level and let go at
/// 240 Hz: every body's motion must stay finite and no tree may fault, and over 10 s it may gain no energy beyond 1 %
/// of its fall's. The load's pull on the light links is a transverse stiffness `T r` far past what the explicit
/// Runge-Kutta steps resolve. The geometric stiffness's armature (`kn-articulation`, `stiff.rs`) slows that swing to
/// what a step resolves (issue #42). The links and load are the real-world extreme: a mass ratio of 9,400 across the
/// joint, under the core's 10,000 (`crate::limits`). The case this replaced (1 g links under 100 t, a ratio of 1e8 and
/// a density of 1.5e8 kg/m³) is refused by the core since the owner limited it to real values (2026-12-11).
#[test]
fn a_light_chain_holds_a_heavy_load() {
    const LOAD: f64 = 50_000.0;
    let settings =
        crate::Settings { step: kn_units::Seconds::new(1.0 / 240.0), substeps: 1, ..crate::Settings::default() };
    let mut world = World::new(settings);
    let top = DVec3::new(0.0, 5.0, 0.0);
    let anchor =
        world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(top))).unwrap();
    let (mut prev, mut at, mut links) = (anchor, top, Vec::new());
    let capsule = Shape::Capsule { half_length: Meters::new(0.1), radius: Meters::new(0.03) };
    // The block: 50 t of steel, a cube of (50,000 / 7,850)^(1/3) m.
    let side = (LOAD / Material::STEEL.density.value()).cbrt();
    for (shape, half) in [(capsule, 0.13), (capsule, 0.13), (Shape::cuboid(DVec3::splat(side)), side / 2.0)] {
        let density = kn_units::KilogramsPerCubicMeter::new(if half > 0.13 {
            LOAD / shape.volume().value()
        } else {
            Material::STEEL.density.value()
        });
        let link = world
            .add_body(&BodyDesc::dynamic(
                shape,
                Material { density, ..Material::STEEL },
                Pose::at(at + DVec3::X * half),
            ))
            .unwrap();
        world.add_joint(prev, link, &desc_at(&world, JointKind::Ball, prev, link, at, DVec3::X)).unwrap();
        (prev, at) = (link, at + DVec3::X * 2.0 * half);
        links.push(link);
    }
    let energy = |w: &World| {
        let pe: f64 = links
            .iter()
            .map(|&b| {
                let m = crate::MassProperties::of(&w.shape(b).unwrap(), &w.material(b).unwrap()).mass.value();
                m * 9.80665 * w.pose(b).unwrap().position.y
            })
            .sum();
        w.kinetic_energy().value() + pe
    };
    let e0 = energy(&world);
    let fall = LOAD * 9.80665 * (0.52 + side / 2.0);
    for n in 0..2400 {
        world.step();
        let finite = links.iter().all(|&b| world.velocity(b).is_some_and(|(v, w)| v.is_finite() && w.is_finite()));
        assert!(finite && world.faults() == 0, "step {n}: finite {finite}, faults {}", world.faults());
        let gained = energy(&world) - e0;
        assert!(gained < 0.01 * fall, "step {n}: gained {gained} J");
    }
}

/// A point `s` metres along a rope's path: level from `start` to the top of a bar of lay radius `r` centred at
/// `centre`, a quarter turn over it, then straight down.
fn over_bar(start: DVec3, centre: DVec3, r: f64, s: f64) -> DVec3 {
    let level = centre.x - start.x;
    let arc = core::f64::consts::FRAC_PI_2 * r;
    if s <= level {
        start + DVec3::X * s
    } else if s <= level + arc {
        let a = (s - level) / r;
        centre + DVec3::new(kn_math::det::sin(a), kn_math::det::cos(a), 0.0) * r
    } else {
        centre + DVec3::new(r, -(s - level - arc), 0.0)
    }
}

/// A steel rope of 12 cm capsule links (2 cm radius) anchored to a post 0.3 m from a fixed 0.45 m bar, laid over it
/// and hanging 2 m down with a `load` kg block (a 0.9 m cube) on its end, as a hoist rope runs over a boom's sheave. Stepped for
/// `seconds` at 240 Hz with `substeps`; returns how far the block sank.
fn rope_over_bar(load: f64, seconds: u32, substeps: usize) -> f64 {
    let settings =
        crate::Settings { step: kn_units::Seconds::new(1.0 / 240.0), substeps, ..crate::Settings::default() };
    let mut world = World::new(settings);
    let along_z = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let centre = DVec3::new(0.0, 5.0, 0.0);
    let bar = Shape::Capsule { half_length: Meters::new(0.5), radius: Meters::new(0.45) };
    world.add_body(&BodyDesc::fixed(bar, Material::STEEL, Pose::new(centre, along_z))).unwrap();
    let r = 0.45 + 0.021;
    let start = DVec3::new(-0.3, centre.y + r, 0.0);
    let post = Shape::cuboid(DVec3::splat(0.05));
    let mut prev = world.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(start - DVec3::X * 0.05))).unwrap();
    let (pitch, length) = (0.12, 0.3 + core::f64::consts::FRAC_PI_2 * r + 2.0);
    let mut at = start;
    let mut s = pitch;
    while s <= length {
        let next = over_bar(start, centre, r, s);
        let shape = Shape::Capsule { half_length: Meters::new((pitch - 0.04) / 2.0), radius: Meters::new(0.02) };
        let pose = Pose::new((at + next) * 0.5, DQuat::from_rotation_arc(DVec3::X, (next - at).normalize()));
        let link = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose)).unwrap();
        world.add_joint(prev, link, &desc_at(&world, JointKind::Ball, prev, link, at, next - at)).unwrap();
        (prev, at, s) = (link, next, s + pitch);
    }
    // A 0.9 m cube: 5 t in it is 6,900 kg/m³, under steel's density and the core's limit.
    let block = Shape::cuboid(DVec3::splat(0.9));
    let density = kn_units::KilogramsPerCubicMeter::new(load / block.volume().value());
    let pose = Pose::at(at - DVec3::Y * 0.45);
    let hung = world.add_body(&BodyDesc::dynamic(block, Material { density, ..Material::STEEL }, pose)).unwrap();
    world.add_joint(prev, hung, &desc_at(&world, JointKind::Ball, prev, hung, at, DVec3::Y)).unwrap();
    let y0 = world.pose(hung).unwrap().position.y;
    for _ in 0..seconds * 240 {
        world.step();
    }
    y0 - world.pose(hung).unwrap().position.y
}

/// A rope anchored at one end and laid over a bar holds its load: the block sinks no more than the rope's links
/// settle onto the bar, 2 cm, at 1, 4 and 16 substeps. Still failing: the stress gate's crane lets its 4.6 t load
/// through its boom's sheave this way. Each link's contact is a soft spring of `m ω²` with `m` the row's own
/// effective mass, a link's kilogram or two, so under a wrap's `T θ` the rope settles `T θ / (m ω²)` into the bar:
/// about 12 cm a link for 5 t at 16 substeps. Stiffer contacts (by the load they carry, or exact clusters) fling
/// the block instead: the contact forces held through the free motion do work while the links move along their
/// normals, and the push-out of overlap lifts the load through the positions (issue #48, decisions §18).
#[test]
#[ignore = "open: a rope's contacts on a sheave under load sink or fling it (issue #48)"]
fn a_rope_over_a_bar_holds_its_load() {
    for substeps in [1, 4, 16] {
        for load in [50.0, 500.0, 5000.0] {
            let sank = rope_over_bar(load, 2, substeps);
            assert!(sank.abs() < 0.02, "{load} kg at {substeps} substeps: sank {sank} m");
        }
    }
}

/// A boom lifted by a pinned cylinder is stepped without splitting: its rod meets the loop pin on its own slider's
/// axis, where the tension only pulls along the rod and cannot swing it. The pin's lever was read as the distance
/// from the rod's joint, a rounding's 1e-12 m here as in scene A, so its loop's frequency `√(T / m r)` came out near
/// 1e9 rad/s and every step was split as far as it goes (scene A ran its steps in sixteen parts for this alone).
#[test]
fn a_cylinder_pinned_on_its_own_axis_does_not_split_the_step() {
    let (mut w, _, _) = super::boom_on_a_cylinder_off(None, 1e-12, false);
    let substeps = w.settings().substeps;
    for _ in 0..60 {
        w.step();
    }
    assert_eq!(w.substeps_last(), substeps);
}

/// Six 1 g capsules in a chain folded back on itself, as the stress gate's fuzzer drew it (seed 300132): two balls
/// from a fixed anchor, two hinges at their lower stops, then two welds, the welded links lying across each other.
/// Links welded to each other through a third cannot part, so a contact between them moves nothing; its mass came
/// from rounding in the cancelling response, and the impulse it gave sent the chain to NaN, a tree fault in its
/// first step. Every link must stay finite and below 50 m/s through a second, with no fault.
#[test]
fn links_welded_across_each_other_do_not_collide() {
    let mut world = World::new(crate::Settings::default());
    let start = DVec3::new(0.0, 9.178853260478697, 0.0);
    let anchor =
        world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::at(start))).unwrap();
    let hinge = |hi: f64| JointKind::Hinge { limits: Some([kn_units::Radians::new(0.0), kn_units::Radians::new(hi)]) };
    let chain = [
        (DVec3::new(-0.500631444121878, -0.7210120843385451, 0.4790717392982283), JointKind::Ball),
        (DVec3::new(-0.6353628718448411, -0.04335753820643217, -0.7709955544370887), JointKind::Ball),
        (DVec3::new(0.39923658592653066, 0.18145898472661887, 0.898711736498257), hinge(0.4740789083688214)),
        (DVec3::new(0.7170831939637176, -0.6025907903053662, -0.35025138454251314), hinge(1.4126464042127693)),
        (DVec3::new(-0.41717877390829883, 0.5924482358400714, -0.6891784663281025), JointKind::Fixed),
        (DVec3::new(0.46291313855491295, -0.3432965423355289, 0.8172263518595753), JointKind::Fixed),
    ];
    let shape = Shape::Capsule { half_length: Meters::new(0.1), radius: Meters::new(0.03) };
    let density = kn_units::KilogramsPerCubicMeter::new(1e-3 / shape.volume().value());
    let (mut prev, mut at, mut links) = (anchor, start, Vec::new());
    for (dir, kind) in chain {
        let pose = Pose::new(at + dir * 0.13, DQuat::from_rotation_arc(DVec3::X, dir));
        let link = world.add_body(&BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, pose)).unwrap();
        world.add_joint(prev, link, &desc_at(&world, kind, prev, link, at, dir)).unwrap();
        (prev, at) = (link, at + dir * 0.26);
        links.push(link);
    }
    for n in 0..60 {
        world.step();
        let fastest =
            links.iter().map(|&b| world.velocity(b).map_or(f64::NAN, |(v, _)| v.length())).fold(0.0, f64::max);
        assert!(fastest < 50.0 && world.faults() == 0, "step {n}: fastest {fastest} m/s, faults {}", world.faults());
    }
}

/// A chain the stress gate's fuzzer drew on the real ranges (seed 200012; issue #43): from a fixed anchor, a 1.8 kg rod
/// on a sprung hinge at its stop, a 13.7 g block on a sprung hinge, a 1.5 kg bar welded to that block, and a 0.6 g
/// capsule on a hinge. The bar starts across the rod. Their contact rows' masses were 4e6 to 1e11 kg with the springs
/// (1.6e8 and 3.8e7 N·m/rad). The rows are not held by the tree's own joints: each row's response is 0.07 to 1 of its
/// sides' responses alone, so #58's test for dependent rows does not drop them. Their impulses,
/// held through the next free motion, were forces of up to 2.2e12 N on the rod, and the chain went to NaN in its first
/// step. Without the springs it still faults in its first step, its rows' masses then 1e2 to 1e4 kg. Every link must
/// stay finite and below 50 m/s through a second, with no fault.
#[test]
#[ignore = "open: contacts between a tree's own links fault its free motion (issue #43)"]
fn a_chain_with_a_bar_across_its_own_rod_stays_finite() {
    let mut world = World::new(crate::Settings::default());
    let start = DVec3::new(0.0, 17.35409005370175, 0.0);
    let anchor =
        world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::at(start))).unwrap();
    let sprung = |k: f64, d: f64| crate::Compliance {
        angular_stiffness: kn_units::NewtonMetersPerRadian::new(k),
        angular_damping: kn_units::NewtonMeterSecondsPerRadian::new(d),
        ..crate::Compliance::default()
    };
    let stop =
        JointKind::Hinge { limits: Some([kn_units::Radians::new(0.0), kn_units::Radians::new(1.167813593697411)]) };
    let free = JointKind::Hinge { limits: None };
    let block = |x: f64, y: f64, z: f64| Shape::Box { half_extents: DVec3::new(x, y, z) };
    let chain = [
        (
            DVec3::new(-0.8772433573424279, 0.151192645662618, 0.45561483283155263),
            Shape::Cylinder { half_length: Meters::new(0.6419793658313), radius: Meters::new(0.02859300951158688) },
            1.2839587316626,
            1.8044362389139037,
            stop,
            Some(sprung(160_654_915.48383015, 83_540.004_740_486_82)),
        ),
        (
            DVec3::new(0.1227586631009314, -0.590079088388693, -0.797958006464025),
            block(0.004037190037392811, 0.010063886543255761, 0.005165098278852759),
            0.008074380074785621,
            0.01369585657744186,
            free,
            Some(sprung(38_484_130.74396261, 6_546.196_684_767_649)),
        ),
        (
            DVec3::new(-0.49433636730177105, -0.40592604492180706, 0.7686713224890258),
            block(0.13549364625362856, 0.017102579590200447, 0.005649184525299007),
            0.2709872925072571,
            1.4953863675983727,
            JointKind::Fixed,
            None,
        ),
        (
            DVec3::new(-0.8894635175505756, -0.2244266919752888, -0.39810464814616964),
            Shape::Capsule {
                half_length: Meters::new(0.003802695778500823),
                radius: Meters::new(0.015515438647691192),
            },
            0.038636268852384026,
            0.0005799508945780303,
            free,
            None,
        ),
    ];
    let (mut prev, mut at, mut links) = (anchor, start, Vec::new());
    for (dir, shape, len, kg, kind, spring) in chain {
        let density = kn_units::KilogramsPerCubicMeter::new(kg / shape.volume().value());
        let pose = Pose::new(at + dir * (len / 2.0), DQuat::from_rotation_arc(DVec3::X, dir.normalize()));
        let link = world.add_body(&BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, pose)).unwrap();
        let mut desc = desc_at(&world, kind, prev, link, at, dir);
        if let Some(c) = spring {
            desc = desc.with_compliance(c);
        }
        world.add_joint(prev, link, &desc).unwrap();
        (prev, at) = (link, at + dir * len);
        links.push(link);
    }
    for n in 0..60 {
        world.step();
        let fastest =
            links.iter().map(|&b| world.velocity(b).map_or(f64::NAN, |(v, _)| v.length())).fold(0.0, f64::max);
        assert!(fastest < 50.0 && world.faults() == 0, "step {n}: fastest {fastest} m/s, faults {}", world.faults());
    }
}
