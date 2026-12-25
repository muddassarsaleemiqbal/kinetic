//! Two worlds stepped apart and then joined go on as one world that held both from the start would.

use kn_math::DVec3;
use kn_units::{Newtons, Radians};

use super::{ground, sixtieth};
use crate::{BallLimits, BodyDesc, ExternalKind, JointDesc, JointKind, Material, Pose, RowSide, Shape, World};

/// A falling hinged pair and a stack of three boxes, around `x`.
fn scene(w: &mut World, x: f64) {
    let size = DVec3::new(0.4, 0.1, 0.1);
    let at = |dx: f64, y: f64| Pose::at(DVec3::new(x + dx, y, 0.0));
    let a = w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, at(0.0, 1.0))).unwrap();
    let b = w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, at(0.4, 1.0))).unwrap();
    let hinge = JointDesc::new(
        JointKind::Hinge { limits: None },
        DVec3::new(0.2, 0.0, 0.0),
        DVec3::new(-0.2, 0.0, 0.0),
        DVec3::Z,
    );
    w.add_joint(a, b, &hinge).unwrap();
    for k in 0..3 {
        let y = 0.051 + 0.101 * f64::from(k);
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, at(2.0, y))).unwrap();
    }
}

/// A bar swinging to its ball's limits off the ground's body, and a block sliding by the friction of one row on another,
/// around `x`.
fn held(w: &mut World, x: f64) {
    let ground = w.bodies().next().unwrap();
    let at = |dx: f64, y: f64| Pose::at(DVec3::new(x + dx, y, 0.0));
    let size = DVec3::new(0.4, 0.1, 0.1);
    let mast = w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, at(4.0, 2.0))).unwrap();
    let ball = JointDesc::new(
        JointKind::Ball,
        w.pose(ground).unwrap().inverse().transform_point(DVec3::new(x + 3.8, 2.0, 0.0)),
        DVec3::X * -0.2,
        DVec3::X,
    );
    let ball = w.add_joint(ground, mast, &ball).unwrap();
    let limits = BallLimits { swing: Radians::new(0.3 + 0.01 * x), twist: [Radians::new(-0.2), Radians::new(0.2)] };
    assert!(w.set_ball_limits(ball, Some(limits)));
    let sliding = BodyDesc {
        velocity: DVec3::new(3.0, 0.0, 0.0),
        ..BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1 + 0.01 * x)), Material::STEEL, at(6.0, 2.0))
    };
    let block = w.add_body(&sliding).unwrap();
    let mut row = |force: DVec3, kind| {
        let side = RowSide::Body { body: block, force, point: DVec3::new(x + 6.0, 2.0, 0.0), moment: DVec3::ZERO };
        w.add_external_row(&[side], kind).unwrap()
    };
    let normal = row(DVec3::Y, ExternalKind::Unilateral { gap: 0.0 });
    let friction = row(DVec3::X, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate: 0.0 });
    assert!(w.tie_friction(friction, normal, 0.1, Newtons::new(0.0)));
}

fn state(w: &World) -> String {
    let mut out = String::new();
    w.write_state(&mut out).unwrap();
    out
}

/// The joined world's state after 1.5 s apart and 1.5 s joined is the shared world's after 3 s, bit for bit: the
/// two scenes never touch, so sharing a world changes nothing for either.
#[test]
fn two_worlds_joined_go_on_as_one_world() {
    let mut both = World::default();
    ground(&mut both);
    scene(&mut both, 0.0);
    held(&mut both, 0.0);
    scene(&mut both, 20.0);
    held(&mut both, 20.0);
    let (mut a, mut b) = (World::default(), World::default());
    ground(&mut a);
    ground(&mut b);
    scene(&mut a, 0.0);
    held(&mut a, 0.0);
    scene(&mut b, 20.0);
    held(&mut b, 20.0);
    for _ in 0..90 {
        sixtieth(&mut both);
        sixtieth(&mut a);
        sixtieth(&mut b);
    }
    let ids: Vec<_> = b.bodies().collect();
    let joined = a.absorb(&b).unwrap();
    let moved: Vec<_> = ids.into_iter().map(|id| joined.body(id)).collect();
    assert_eq!(moved, a.bodies().take(1).chain(a.bodies().skip(8)).collect::<Vec<_>>());
    for _ in 0..90 {
        sixtieth(&mut both);
        sixtieth(&mut a);
    }
    assert_eq!(state(&a), state(&both));
}

/// Two scenes that fall asleep together with nothing else awake keep the contacts they would keep beside a body
/// still moving far away, bit for bit, at every frame: a world stands still only once a search has found its last
/// sleepers' pairs where they sleep, as a search does while anything else is awake (the join above failed when one
/// did not).
#[test]
fn a_world_asleep_keeps_the_contacts_of_one_still_awake() {
    let (mut alone, mut beside) = (World::default(), World::default());
    for w in [&mut alone, &mut beside] {
        ground(w);
        scene(w, 0.0);
        scene(w, 20.0);
    }
    let far = Pose::at(DVec3::new(500.0, 10.0, 0.0));
    let faller = beside.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, far)).unwrap();
    let points = |w: &World| {
        let pairs = w.contacts.pairs().iter().filter(|p| p.b != faller.0);
        pairs.map(|p| format!("{} {} {:?}", p.a, p.b, w.contacts.points_of(p))).collect::<Vec<_>>()
    };
    for frame in 0..120 {
        sixtieth(&mut alone);
        sixtieth(&mut beside);
        assert_eq!(points(&alone), points(&beside), "frame {frame}");
    }
    assert!(alone.bodies().skip(1).all(|b| alone.is_asleep(b)), "both scenes sleep");
    assert!(!beside.is_asleep(faller), "the far box still falls");
}

/// A light cube under a block 27 times as heavy, and six more cubes beside it, for a tenth of a second: long enough for its
/// load to count as held (`world/loaded.rs`). The world, and the cube.
fn pressed() -> (World, crate::BodyId) {
    let mut w = World::default();
    ground(&mut w);
    let cube = |size: f64, x: f64, y: f64| {
        BodyDesc::dynamic(Shape::cuboid(DVec3::splat(size)), Material::STEEL, Pose::at(DVec3::new(x, y, 0.0)))
    };
    let light = w.add_body(&cube(0.1, 0.0, 0.05)).unwrap();
    w.add_body(&cube(0.3, 0.0, 0.25)).unwrap();
    for k in 0..6 {
        w.add_body(&cube(0.1, 1.0 + f64::from(k), 0.05)).unwrap();
    }
    for _ in 0..24 {
        w.step();
    }
    assert!(w.pressed[light.0] != Default::default(), "the cube carries 28 times its weight");
    (w, light)
}

/// A world takes in what the other's bodies have carried, and for how long.
#[test]
fn a_load_held_until_the_worlds_joined_is_held_on() {
    let (other, light) = pressed();
    let mut w = World::default();
    ground(&mut w);
    let high = Pose::at(DVec3::new(0.0, 100.0, 0.0));
    for _ in 0..3 {
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, high)).unwrap();
    }
    for _ in 0..24 {
        w.step();
    }
    let joined = w.absorb(&other).unwrap();
    assert_eq!(w.pressed[joined.body(light).0], other.pressed[light.0]);
}

/// Lifted off, a cube carries nothing more: the load it had held is not the first of the blow it comes down with, which would
/// split the step for it at once, and stiffen the contact that throws it back.
#[test]
fn a_load_is_let_go_in_the_air() {
    let (mut w, light) = pressed();
    w.teleport(light, Pose::at(DVec3::new(0.0, 5.0, 0.0)), DVec3::ZERO, DVec3::ZERO).unwrap();
    w.step();
    assert!(w.pressed[light.0] == Default::default(), "{:?}", w.pressed[light.0]);
}
