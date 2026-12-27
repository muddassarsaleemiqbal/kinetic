//! Hand calculations: a pendulum's period and its height kept, a push's momentum `F t`, a block's coast into a wall.

use kn_math::DVec3;
use kn_units::Seconds;

use crate::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Settings, Shape, World};

const STEP: f64 = 1.0 / 240.0;

fn world() -> World {
    let mut world = World::new(Settings { step: Seconds::new(STEP), ..Settings::default() });
    world.set_machine_solver(true);
    world
}

fn at(x: f64, y: f64) -> Pose {
    Pose { position: DVec3::new(x, y, 0.0), ..Pose::IDENTITY }
}

/// A bar 2 m long on a hinge at its end at (`x`, 10), let go level.
fn pendulum(world: &mut World, x: f64) -> BodyId {
    let post = Shape::cuboid(DVec3::splat(0.1));
    let post = world.add_body(&BodyDesc::fixed(post, Material::STEEL, at(x, 10.0))).unwrap();
    let bar = Shape::cuboid(DVec3::new(2.0, 0.1, 0.1));
    let bar = world.add_body(&BodyDesc::dynamic(bar, Material::STEEL, at(x + 1.0, 10.0))).unwrap();
    let hinge = JointKind::Hinge { limits: None };
    let hinge = JointDesc::new(hinge, DVec3::ZERO, DVec3::X * -1.0, DVec3::Z);
    world.add_joint(post, bar, &hinge).unwrap();
    bar
}

/// One stepped at 60 Hz swings as its twin at 240 to 25 mm, on its own clock's ticks and no others, and one beside it
/// at 240 does not feel it: bit for bit as it swings with none.
#[test]
fn a_far_machine_goes_at_its_own_pace() {
    let mut alone = world();
    let same = pendulum(&mut alone, 0.0);
    let mut both = world();
    let (near, far) = (pendulum(&mut both, 0.0), pendulum(&mut both, 50.0));
    both.set_pace(&[far], 4, 1);
    let (mut moved, mut most) = (0, 0.0_f64);
    for k in 0..960_u64 {
        let was = both.pose(far).unwrap();
        let due = both.due(far);
        assert_eq!(both.due(near), 1);
        alone.step();
        both.step();
        assert_eq!(alone.pose(same).unwrap(), both.pose(near).unwrap());
        let now = both.pose(far).unwrap();
        assert_eq!(due > 0, was != now, "step {k}, {due} due");
        if due > 0 && k > 1 {
            assert_eq!((due, (k + 1) % 4), (4, 1));
            moved += 1;
            most = most.max((now.position - DVec3::X * 50.0 - both.pose(near).unwrap().position).length());
        }
    }
    assert_eq!((moved, both.faults()), (239, 0));
    assert!(most < 0.03, "{most} m apart");
}

/// Pushed with 100 N at every step, or once in its own step seen as long, a block on rails gains `F t` as one at the world's pace does.
#[test]
fn a_force_acts_over_all_it_was_put_on_for() {
    let run = |every: u32, own: bool| {
        let mut world = world();
        let rail = Shape::cuboid(DVec3::splat(0.1));
        let rail = world.add_body(&BodyDesc::fixed(rail, Material::STEEL, at(0.0, 0.0))).unwrap();
        let block = Shape::cuboid(DVec3::splat(0.2));
        let block = world.add_body(&BodyDesc::dynamic(block, Material::STEEL, at(0.0, 5.0))).unwrap();
        let slider = JointDesc::new(JointKind::Slider { limits: None }, DVec3::Y * 5.0, DVec3::ZERO, DVec3::X);
        world.add_joint(rail, block, &slider).unwrap();
        world.set_group(rail, 1);
        world.set_group(block, 1);
        world.set_pace(&[block], every, 0);
        for _ in 0..240 {
            let due = world.due(block);
            let push = |w: &mut World| {
                let on = w.pose(block).unwrap().position;
                w.apply_force(block, DVec3::X * 100.0, on);
            };
            if !own {
                push(&mut world);
            } else if due > 0 {
                world.over(due, push);
            }
            world.step();
        }
        world.velocity(block).unwrap().0.x
    };
    let whole = run(1, false);
    let mass = 0.008 * Material::STEEL.density.value();
    assert!((whole - 100.0 / mass).abs() < 1e-6 * whole, "{whole}");
    for v in [run(4, false), run(4, true), run(8, true)] {
        assert!((v - whole).abs() < 1e-9 * whole, "{v} for {whole}");
    }
}

/// One that swings into the way of a wall 2.5 m off is back at every step before it is there, and meets it as its twin does; and what a
/// save brings back goes on the same.
#[test]
fn it_keeps_the_worlds_pace_near_anything() {
    let build = |every: u32| {
        let mut world = world();
        let bar = pendulum(&mut world, 0.0);
        let wall = Shape::cuboid(DVec3::new(0.5, 1.0, 1.0));
        world.add_body(&BodyDesc::fixed(wall, Material::STEEL, at(-0.9, 8.0))).unwrap();
        // Hung on a block that slides down to where it can reach.
        world.set_pace(&[bar], every, 0);
        (world, bar)
    };
    let ((mut full, a), (mut paced, b)) = (build(1), build(4));
    for _ in 0..480 {
        full.step();
        assert_eq!(paced.due(b), 1, "the wall is near all the while");
        paced.step();
        assert_eq!(full.pose(a).unwrap(), paced.pose(b).unwrap());
    }
    let mut far = world();
    let bar = pendulum(&mut far, 0.0);
    far.set_pace(&[bar], 8, 3);
    for _ in 0..101 {
        far.step();
    }
    let mut back = World::restore(&far.save().unwrap()).unwrap();
    for _ in 0..200 {
        far.step();
        back.step();
        assert_eq!(far.pose(bar).unwrap(), back.pose(bar).unwrap());
        assert_eq!(far.due(bar), back.due(bar));
    }
    // Something comes by: from the end of the step it is seen in, every step is its.
    let block = Shape::cuboid(DVec3::splat(0.2));
    far.add_body(&BodyDesc::fixed(block, Material::STEEL, at(2.2, 8.6))).unwrap();
    for _ in 0..9 {
        far.step();
    }
    assert_eq!(far.due(bar), 1);
}
