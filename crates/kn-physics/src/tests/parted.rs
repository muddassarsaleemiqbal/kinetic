//! A world with a machine for each solver: both step in one, each as it does alone.

use kn_articulation::ExternalKind;
use kn_math::DVec3;
use kn_rope::Anchor;
use kn_units::{KilogramsPerMeter, Meters, Newtons, Seconds};

use super::machine::hang;
use crate::{
    BodyDesc, BodyId, JointDesc, JointId, JointKind, MachineRefusal, Material, Member, Pose, RopeDesc, RowSide,
    Section, Settings, Shape, World,
};

fn floor() -> World {
    let mut world = World::new(Settings::default());
    let slab = Shape::cuboid(DVec3::new(60.0, 1.0, 10.0));
    world.add_body(&BodyDesc::fixed(slab, Material::CONCRETE, Pose::at(DVec3::NEG_Y * 3.5))).unwrap();
    world
}

fn crate_at(world: &mut World, at: DVec3, velocity: DVec3, spin: DVec3) -> BodyId {
    let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), Material::CONCRETE, Pose::at(at));
    (desc.velocity, desc.angular_velocity) = (velocity, spin);
    world.add_body(&desc).unwrap()
}

/// What the machine solver takes: a braked trapeze, and a crate that slides over the floor to a stop.
fn machines(world: &mut World) -> ([JointId; 4], [BodyId; 2]) {
    let (joints, bar) = hang(world, 0.3);
    let row = [RowSide::Joint { joint: joints[0], j: DVec3::X }];
    world.add_external_row(&row, ExternalKind::Bounded { cap: 20.0, slope: 0.0, rate: 0.0 }).unwrap();
    (joints, [bar, crate_at(world, DVec3::new(6.0, -2.8, 0.0), DVec3::X * 2.0, DVec3::ZERO)])
}

/// What it does not: a crate on a rope that swings, turns fast enough to split the step, and drags over the floor.
fn hung(world: &mut World, at: DVec3) -> BodyId {
    let beam = Pose::at(DVec3::new(-10.0, 0.0, 0.0));
    let beam = world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, beam)).unwrap();
    let load = crate_at(world, at, DVec3::ZERO, DVec3::new(0.0, 90.0, 0.0));
    let rope = RopeDesc {
        start: (beam, Anchor::Point(DVec3::ZERO)),
        sheaves: vec![],
        end: (load, DVec3::Y * 0.2),
        diameter: Meters::new(0.02),
        mass: KilogramsPerMeter::new(0.0),
        stiffness: Newtons::new(1e6),
        retardation: Seconds::new(0.01),
        tension: Newtons::new(100.0),
    };
    world.add_rope(&rope).unwrap();
    load
}

/// The machines beside the hung crate go as they do in a world of their own on the machine solver, and it as it does in one of its own on the
/// world's: the machines to the last bit, their joints' loads too, and the crate to the last few bits until it first drags over the floor, and to half a millimetre after three seconds of that, each touch solved to its tolerance and no further. Without the rope the whole world is the machine solver's.
#[test]
fn a_world_with_both_solvers_steps_each_part_as_alone() {
    let mut both = floor();
    let (joints, bodies) = machines(&mut both);
    let aside = DVec3::new(-12.0, -2.0, 0.0);
    let load = hung(&mut both, aside);
    both.set_machine_solver(true);
    let mut alone = floor();
    let (their, like) = machines(&mut alone);
    alone.set_machine_solver(true);
    let mut rest = floor();
    let hangs = hung(&mut rest, aside);
    let (mut dragged, mut touches) = (0, Vec::new());
    for n in 0..720 {
        for world in [&mut both, &mut alone, &mut rest] {
            world.step();
        }
        assert!(alone.on_machine_solver() && !both.on_machine_solver());
        assert_eq!(both.machine_refusal(), Some(MachineRefusal::Rope));
        for (a, b) in bodies.iter().zip(&like) {
            assert_eq!(both.pose(*a), alone.pose(*b), "step {n}");
            assert_eq!(both.velocity(*a), alone.velocity(*b), "step {n}");
        }
        both.touches(load, &mut touches);
        dragged += usize::from(!touches.is_empty());
        let apart = (both.pose(load).unwrap().position - rest.pose(hangs).unwrap().position).length();
        assert!(apart < 5e-4, "step {n}: {apart} m");
        for (a, b) in joints.iter().zip(&their) {
            assert_eq!(both.joint_load(*a), alone.joint_load(*b), "step {n}");
        }
    }
    assert!(dragged > 20, "the hung crate drags over the floor for {dragged} steps");
}

/// A crate slides from the machine solver's part into the hung one: from the first touch they are the world's own solver's together, and
/// the two keep what momentum the floor and the rope leave them.
#[test]
fn a_crate_that_strikes_the_hung_one_joins_its_solver() {
    let mut world = floor();
    let load = hung(&mut world, DVec3::new(-10.0, -2.79, 0.0));
    let slides = crate_at(&mut world, DVec3::new(-13.0, -2.79, 0.0), DVec3::X * 9.0, DVec3::ZERO);
    world.set_machine_solver(true);
    let (mut met, mut touches) = (false, Vec::new());
    for _ in 0..480 {
        world.step();
        let gap = (world.pose(slides).unwrap().position - world.pose(load).unwrap().position).length();
        world.touches(slides, &mut touches);
        met |= touches.iter().any(|t| t.other == load && t.force != DVec3::ZERO);
        assert!(gap > 0.35, "{gap} m apart: one is in the other");
    }
    assert!(met, "they never met");
}

/// Rows that come and go on one body, as a tyre's do on rough ground, are no matter to the machines beside it: their solver goes on
/// from where it stood, and they move to the last bit as they do in a world where nothing is edited.
#[test]
fn a_row_that_comes_and_goes_leaves_the_other_machines_their_solver() {
    let build = || {
        let mut world = floor();
        let (_, bodies) = machines(&mut world);
        let pushed = crate_at(&mut world, DVec3::new(-8.0, -2.8, 0.0), DVec3::ZERO, DVec3::ZERO);
        world.set_machine_solver(true);
        (world, bodies, pushed)
    };
    let (mut edited, bodies, pushed) = build();
    let (mut left, like, still) = build();
    let mut row = None;
    for n in 0..360 {
        if n % 5 == 0 {
            match row.take() {
                Some(r) => assert!(edited.remove_external_row(r)),
                None => {
                    let point = edited.pose(pushed).unwrap().position;
                    let side = RowSide::Body { body: pushed, force: DVec3::X, point, moment: DVec3::ZERO };
                    let push = ExternalKind::Bounded { cap: 3000.0, slope: 0.0, rate: 1.0 };
                    row = Some(edited.add_external_row(&[side], push).unwrap());
                }
            }
        }
        edited.step();
        left.step();
        assert!(edited.on_machine_solver());
        for (a, b) in bodies.iter().zip(&like) {
            assert_eq!(edited.pose(*a), left.pose(*b), "step {n}");
            assert_eq!(edited.velocity(*a), left.velocity(*b), "step {n}");
        }
    }
    let went = edited.pose(pushed).unwrap().position.x - left.pose(still).unwrap().position.x;
    assert!(went > 0.3, "the row pushed its crate {went} m");
}

/// A 27 kg ram at 5 m/s meets the end of a bar that a 20 mm weld holds to a wall, 30 m from everything else: the weld and the two bodies.
fn rammed(world: &mut World) -> (JointId, [BodyId; 2]) {
    let far = DVec3::X * 30.0;
    let wall = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.4)), Material::CONCRETE, Pose::at(far));
    let wall = world.add_body(&wall).unwrap();
    let bar = Shape::cuboid(DVec3::new(0.1, 0.025, 0.025));
    let bar = world.add_body(&BodyDesc::dynamic(bar, Material::STEEL, Pose::at(far + DVec3::X * 0.5))).unwrap();
    let side = Meters::new(0.02);
    let member = Member { section: Section::Rectangle { y: side, z: side }, material: Material::STEEL };
    let weld = JointDesc::new(JointKind::Fixed, DVec3::X * 0.4, DVec3::X * -0.1, DVec3::X).with_member(member);
    let weld = world.add_joint(wall, bar, &weld).unwrap();
    let at = Pose::at(far + DVec3::new(0.62, 0.3, 0.0));
    let mut ram = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.15)), Material::STEEL, at);
    ram.velocity = DVec3::Y * -5.0;
    (weld, [bar, world.add_body(&ram).unwrap()])
}

/// A break takes its step again for what it can reach alone. The bar's weld keeps it on the world's own solver, and as the step ends the
/// machines beside it, on theirs, stand and go as they do in a world without it, their joints' loads too, and it as it does by itself.
#[test]
fn a_break_leaves_the_machines_beside_it_their_step() {
    let told = |world: &World, bodies: &[BodyId]| -> Vec<DVec3> {
        bodies.iter().flat_map(|&b| [world.pose(b).unwrap().position, world.velocity(b).unwrap().0]).collect()
    };
    // The step the weld broke in, or `steps`; and where the machines are after it and what they bear, then the bar and the ram.
    let goes = |others: bool, struck: bool, steps: u32| {
        let mut world = floor();
        let others = others.then(|| {
            // By themselves they have the hung crate for company on the other solver.
            if !struck {
                hung(&mut world, DVec3::new(-12.0, -2.0, 0.0));
            }
            machines(&mut world)
        });
        let struck = struck.then(|| rammed(&mut world));
        world.set_machine_solver(true);
        let broke = |world: &World| struck.is_some_and(|(weld, _)| world.is_broken(weld));
        let took = (1..=steps).find(|_| {
            world.step();
            broke(&world)
        });
        assert_eq!(took.is_some(), struck.is_some(), "the weld breaks");
        let rest = others.map_or(Vec::new(), |(joints, bodies)| {
            let bears = joints.into_iter().filter_map(|j| world.joint_load(j)).flat_map(|l| [l.force, l.moment]);
            bears.chain(told(&world, &bodies)).collect()
        });
        (took.unwrap_or(steps), rest, told(&world, struck.as_ref().map_or(&[], |(_, s)| s)))
    };
    let (at, others, struck) = goes(true, true, 120);
    let ((_, left, _), (alone_at, _, alone)) = (goes(true, false, at), goes(false, true, 120));
    assert_eq!(at, alone_at, "the step it breaks in");
    for (with, by_itself) in others.iter().chain(&struck).zip(left.iter().chain(&alone)) {
        let apart = (*with - *by_itself).length();
        assert!(apart < 1e-12 * (1.0 + with.length()), "{with} beside the others, {by_itself} without, at step {at}");
    }
}
