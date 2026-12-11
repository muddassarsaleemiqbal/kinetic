//! A body's mass given, a body removed, and the loads on a body read: what rigid groups of welded parts need
//! (issue #56).

use kn_math::DVec3;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms};

use super::ground;
use crate::{BodyDesc, BodyLoad, JointDesc, JointKind, MassProperties, Material, Pose, Settings, Shape, World};

/// A body given its mass and inertia moves by them, not by its shape: pushed off-centre by `F` for one second in no
/// gravity, a 0.1 m steel cube given 500 kg and `I_z` 20 kg·m² reaches `v = F t / m` and `ω = r F t / I`
/// (Newton's second law, and Euler's for a principal axis).
#[test]
fn a_body_given_its_mass_moves_by_it() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let i = KilogramMetersSquared::new(20.0);
    let mass = MassProperties { mass: Kilograms::new(500.0), inertia: [i; 3], volume: CubicMeters::new(0.001) };
    let cube = Shape::cuboid(DVec3::splat(0.05));
    let b = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::IDENTITY).with_mass(mass));
    let (f, r) = (100.0, 0.4);
    let steps = 60;
    for _ in 0..steps {
        let at = w.pose(b).unwrap().position;
        w.apply_force(b, DVec3::X * f, at + DVec3::Y * r);
        w.step();
    }
    let (v, om) = w.velocity(b).unwrap();
    assert!((v.x - f / 500.0).abs() < 1e-9, "v {v}");
    // The force turns with nothing: the moment is r F about −z while the body turns (it is a sphere in inertia).
    assert!((om.z + r * f / 20.0).abs() < 1e-6, "ω {om}");
}

/// A link taken out of a hanging chain drops what hung from it: the bob falls freely, `½ g t²` in half a second, and
/// the removed link is gone from the world.
#[test]
fn a_removed_link_lets_what_hung_from_it_fall() {
    let mut w = World::new(Settings::default());
    let post =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y * 10.0)));
    let rod = Shape::cuboid(DVec3::new(0.02, 0.25, 0.02));
    let link = w.add_body(&BodyDesc::dynamic(rod, Material::STEEL, Pose::at(DVec3::Y * 9.65)));
    let bob =
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y * 9.3)));
    let ball = |at: f64| JointDesc::new(JointKind::Ball, DVec3::Y * at, DVec3::Y * 0.25, DVec3::X);
    w.add_joint(post, link, &ball(-0.1)).unwrap();
    let mut hang = ball(-0.25);
    hang.anchor_child = DVec3::Y * 0.1;
    w.add_joint(link, bob, &hang).unwrap();
    for _ in 0..30 {
        w.step();
    }
    let y0 = w.pose(bob).unwrap().position.y;
    assert!(w.remove_body(link));
    assert!(w.pose(link).is_none() && w.bodies().all(|b| b != link) && !w.remove_body(link));
    let steps = 30;
    for _ in 0..steps {
        w.step();
    }
    let t = f64::from(steps) / 60.0;
    let fall = y0 - w.pose(bob).unwrap().position.y;
    let expected = 0.5 * Settings::default().gravity.length() * t * t;
    assert!((fall - expected).abs() < 0.01 * expected, "fell {fall} m against {expected}");
}

/// The loads read on a box resting on the ground add up to its weight, and a bob hanging still from a post is held
/// up by its joint's load, `m g`; read after half a second, before they sleep.
#[test]
fn the_loads_on_a_resting_body_add_up_to_its_weight() {
    let mut w = World::new(Settings::default());
    ground(&mut w);
    let cube = Shape::cuboid(DVec3::splat(0.25));
    let resting = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::Y * 0.25)));
    let post = w.add_body(&BodyDesc::fixed(
        Shape::cuboid(DVec3::splat(0.1)),
        Material::STEEL,
        Pose::at(DVec3::new(5.0, 3.0, 0.0)),
    ));
    let bob = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(5.0, 2.5, 0.0))));
    w.add_joint(post, bob, &JointDesc::new(JointKind::Ball, DVec3::Y * -0.25, DVec3::Y * 0.25, DVec3::X)).unwrap();
    for _ in 0..30 {
        w.step();
    }
    assert!(!w.is_asleep(resting) && !w.is_asleep(bob));
    let g = Settings::default().gravity.length();
    let mut loads: Vec<BodyLoad> = Vec::new();
    for body in [resting, bob] {
        w.body_loads(body, &mut loads);
        let weight = MassProperties::of(&cube, &Material::STEEL).mass.value() * g;
        let up: f64 = loads.iter().map(|l| l.force.y).sum();
        assert!((up - weight).abs() < 0.005 * weight, "{} loads hold {up} N against {weight} N", loads.len());
    }
}
