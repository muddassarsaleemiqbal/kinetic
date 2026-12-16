//! Spawn at rest (`damage-wear-structure.md` §7.2 (3), #59, `docs/decisions.md` §111): a vehicle laid touching the
//! ground starts at rest, so loading a scene is not a drop.

use super::ground;
use kn_math::{DQuat, DVec3};
use kn_units::{Meters, Seconds};

use crate::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Settings, Shape, World};

const G: f64 = 9.806_65;

/// A steel cart laid as a scene lays a vehicle, touching the ground and unloaded: a 1.0 × 0.1 × 0.4 m chassis hinged
/// at either end, about the axle (z), to a 0.2 m wheel block whose underside is on the ground. Its chassis, its
/// wheels, and the masses of each.
fn cart(w: &mut World) -> (BodyId, [BodyId; 2], f64, f64) {
    ground(w);
    let density = Material::STEEL.density.value();
    let block = |w: &mut World, size: DVec3, at: DVec3| {
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(at))).unwrap()
    };
    let chassis = block(w, DVec3::new(1.0, 0.1, 0.4), DVec3::new(0.0, 0.3, 0.0));
    let mut wheels = [chassis; 2];
    for (wheel, x) in wheels.iter_mut().zip([-0.4, 0.4]) {
        let centre = DVec3::new(x, 0.1, 0.0);
        *wheel = block(w, DVec3::splat(0.2), centre);
        let axle = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::new(x, -0.2, 0.0), DVec3::ZERO, DVec3::Z);
        w.add_joint(chassis, *wheel, &axle).unwrap();
    }
    (chassis, wheels, density * 0.04, density * 0.008)
}

/// One step's vertical reactions: the ground's on the wheels and the axles' on the chassis (N).
fn reactions(w: &World, chassis: BodyId, wheels: [BodyId; 2]) -> (f64, f64) {
    let mut touches = Vec::new();
    let mut ground = 0.0;
    for wheel in wheels {
        w.touches(wheel, &mut touches);
        ground += touches.iter().map(|t| t.force.y).sum::<f64>();
    }
    let mut loads = Vec::new();
    w.body_loads(chassis, &mut loads);
    (ground, loads.iter().map(|l| l.force.y).sum())
}

/// Laid and stepped, the cart already reads its static reactions on its first step (statics, by hand: the ground
/// carries the whole cart and the axles the chassis) and holds them, within 0.5 %, over a quarter second, and stands
/// still: the world's rows solve a laid body's rest in the step itself, with no settling. (`kn-implicit`'s compliant
/// rows do not, and settle a vehicle before it starts: `Solver::settle`.)
#[test]
fn a_cart_laid_on_the_ground_starts_at_rest() {
    let mut w = World::default();
    let (chassis, wheels, body, wheel) = cart(&mut w);
    let whole = (body + 2.0 * wheel) * G;
    for step in 0..60 {
        w.step();
        let (ground, axles) = reactions(&w, chassis, wheels);
        assert!((ground / whole - 1.0).abs() < 0.005, "step {step}: ground {ground} N against {whole}");
        assert!((axles / (body * G) - 1.0).abs() < 0.005, "step {step}: axles {axles} N against {}", body * G);
    }
    for b in [chassis, wheels[0], wheels[1]] {
        let (v, omega) = w.velocity(b).unwrap();
        assert!(v.length() < 1e-3 && omega.length() < 1e-3, "{b:?}: {v} m/s, {omega} rad/s");
    }
}

/// A steel wagon laid on the ground as scene I lays one: a 7.0 × 0.1 × 1.9 m chassis plate hinged across (z) to four
/// 0.5 m wheels, 0.3 m wide, at x = ±2.8 m, z = ±1.1 m. Its chassis, its wheels, and its weight (N).
fn wagon(w: &mut World) -> (BodyId, [BodyId; 4], f64) {
    ground(w);
    let steel =
        |w: &mut World, shape: Shape, pose: Pose| w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose)).unwrap();
    let chassis = steel(w, Shape::cuboid(DVec3::new(7.0, 0.1, 1.9)), Pose::at(DVec3::new(0.0, 1.0, 0.0)));
    let wheel = Shape::Cylinder { half_length: Meters::new(0.15), radius: Meters::new(0.5) };
    // A cylinder lies along its x axis: turned to lie along z, across the wagon.
    let across = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    let mut wheels = [chassis; 4];
    for (id, (x, z)) in wheels.iter_mut().zip([(2.8, 1.1), (2.8, -1.1), (-2.8, 1.1), (-2.8, -1.1)]) {
        *id = steel(w, wheel, Pose::new(DVec3::new(x, 0.5, z), across));
        let mut axle = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::new(x, -0.5, z), DVec3::ZERO, DVec3::X);
        // The hinge's axis is its frame's x: across the wagon on the chassis, along the wheel's own axis on it.
        axle.frame_parent = across;
        w.add_joint(chassis, *id, &axle).unwrap();
    }
    let volume = 7.0 * 0.1 * 1.9 + 4.0 * core::f64::consts::PI * 0.5 * 0.5 * 0.3;
    (chassis, wheels, volume * Material::STEEL.density.value() * G)
}

/// Laid at rest with nothing pushing it sideways, the wagon's wheels take no sideways friction from the ground: by
/// statics the ground's sideways forces on it sum to nothing, and friction acts only against a slip (Coulomb), so with
/// none to resist there is none, not a pair of equal and opposite pushes on its two sides. The rigid wagon on its eight
/// tread points admits such a pair, and the order the solve took the points in left one: each wheel was pushed toward
/// the wagon's middle by 0.36 of its weight on the ground, which the rims read as a sideways bend (#107). Its weight
/// stays on the ground, within 0.5 %.
#[test]
fn a_wagon_laid_on_the_ground_takes_no_sideways_friction() {
    let mut w = World::new(Settings { step: Seconds::new(1.0 / 240.0), ..Settings::default() });
    let (_, wheels, weight) = wagon(&mut w);
    let mut touches = Vec::new();
    for step in 0..24 {
        w.step();
        let mut up = 0.0;
        for &wheel in &wheels {
            w.touches(wheel, &mut touches);
            up += touches.iter().map(|t| t.force.y).sum::<f64>();
            let side: f64 = touches.iter().map(|t| t.force.z).sum();
            assert!(side.abs() < 1e-6 * weight, "step {step}, wheel {wheel:?}: {side:.0} N sideways");
        }
        assert!((up / weight - 1.0).abs() < 0.005, "step {step}: {up:.0} N on the ground against {weight:.0}");
    }
}
