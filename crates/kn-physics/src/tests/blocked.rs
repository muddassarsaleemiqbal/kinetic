//! A contact along a direction a joint blocks moves nothing (the round 11b review, finding 3).

use super::sixtieth;
use kn_math::{DMat3, DQuat, DVec3};

use super::joint_here;
use crate::{BodyDesc, JointKind, JointMotion, Material, Pose, Settings, Shape, World};

/// A 1.25 mg foam lever 5 cm long and 5 mm square (the smallest part and the lightest density the core takes: 1
/// kg/m³), hinged to the world at one end, its face pressed 1 mm into a fixed plate whose normal is the hinge's axis (a
/// thrust face), in no gravity: the plate's push is along the one direction the hinge holds, so the lever stays still,
/// under 1e-6 rad/s for 10 steps, about each of 200 axes over the sphere. The review worked out that a light link's
/// `Jᵀ Ω J` along a blocked direction at a generic orientation is rounding of order `ε / m`, linear in `ε` where the
/// path walk's is quadratic, and can pass an absolute cutoff of 1e-12; about one of these axes it did (8e-11), and the
/// row's mass of 1e10 spun the lever at 7.1 rad/s.
#[test]
fn a_contact_along_a_blocked_direction_moves_nothing() {
    // The review's axis, then 199 more spread over the sphere (a Fibonacci lattice).
    let golden = core::f64::consts::PI * (3.0 - 5.0_f64.sqrt());
    for i in 0..200_u32 {
        let a = if i == 0 {
            DVec3::ONE.normalize()
        } else {
            let y = 1.0 - 2.0 * (f64::from(i) + 0.5) / 200.0;
            let r = (1.0 - y * y).sqrt();
            DVec3::new(r * (golden * f64::from(i)).cos(), y, r * (golden * f64::from(i)).sin())
        };
        let rate = lever(a);
        assert!(rate < 1e-6, "about {a}: the lever turns at {rate} rad/s");
    }
}

/// The lever about `a`: its fastest turn over 10 steps, rad/s.
fn lever(a: DVec3) -> f64 {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let e1 = a.any_orthonormal_vector();
    let turn = DQuat::from_mat3(&DMat3::from_cols(e1, a, e1.cross(a)));
    let pivot = DVec3::new(0.0, 1.0, 0.0);
    let anchor = Shape::cuboid(DVec3::splat(0.006));
    let anchor = w.add_body(&BodyDesc::fixed(anchor, Material::STEEL, Pose::at(pivot))).unwrap();
    let (length, side) = (0.05, 0.005);
    let centre = pivot + e1 * (length / 2.0);
    let lever = Shape::cuboid(DVec3::new(length, side, side));
    let foam = Material { density: kn_units::KilogramsPerCubicMeter::new(1.0), ..Material::WOOD };
    let lever = w.add_body(&BodyDesc::dynamic(lever, foam, Pose::new(centre, turn))).unwrap();
    let hinge = joint_here(&w, JointKind::Hinge { limits: None }, anchor, lever, pivot, a);
    let hinge = w.add_joint(anchor, lever, &hinge).unwrap();
    // The plate's face 1 mm above the lever's lower face along the axis, reaching past the lever's far end only.
    let plate = Shape::cuboid(DVec3::new(0.04, 0.02, 0.04));
    let plate_at = centre + e1 * 0.01 - a * (side / 2.0 - 0.001 + 0.01);
    w.add_body(&BodyDesc::fixed(plate, Material::STEEL, Pose::new(plate_at, turn))).unwrap();
    let mut fastest = 0.0_f64;
    for _ in 0..10 {
        sixtieth(&mut w);
        let Some(JointMotion::Turning { rate, .. }) = w.joint_motion(hinge) else { return f64::INFINITY };
        fastest = fastest.max(rate.value().abs());
    }
    fastest
}
