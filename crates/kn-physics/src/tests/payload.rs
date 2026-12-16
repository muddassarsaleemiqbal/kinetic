//! What a body carries (`world/payload.rs`): its weight acts at its own centre of mass, its inertia rides the body,
//! and mass that comes or goes at a velocity of its own exchanges momentum with the body. Each against a hand
//! calculation.

use kn_math::{DMat3, DVec3};
use kn_units::Kilograms;

use super::joint_here;

use crate::{BodyDesc, BodyId, JointKind, MassProperties, Material, Payload, Pose, Settings, Shape, World};

/// A 0.2 m steel cube at `at`, its mass and its principal inertia.
fn cube(w: &mut World, at: DVec3) -> (BodyId, f64, f64) {
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let mass = MassProperties::of(&shape, &Material::STEEL);
    let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at))).unwrap();
    (body, mass.mass.value(), mass.inertia[2].value())
}

/// A 2 kg load caught on a 0.2 m steel cube's face, 0.1 m out along x, coming at 6 m/s along y, in no gravity: the
/// pair's momentum is the load's, `m v_in` = 12 kg·m/s (Meriam and Kraige, section 4/7), and its angular momentum
/// about their centre of mass `(x − c) × m v_in` (conserved from the instant of the catch, the centre moving along
/// the momentum). Read after a step from the body's pose and velocity and the pair's combined inertia: the momentum
/// to 1e-9, the angular momentum to 1e-6 (measured 1.2e-7: the exchange is applied over the step, not in an instant,
/// as the body turns about 4 mrad).
/// The body's pose does not move when it takes the load. Let go at the body's own velocity, the load takes nothing,
/// and the body keeps its velocity to 1e-12.
#[test]
fn a_caught_load_brings_its_momentum_and_a_dropped_one_takes_none() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let (body, big, i_own) = cube(&mut w, DVec3::new(0.0, 5.0, 0.0));
    let (m, x, v_in) = (2.0, DVec3::new(0.1, 0.0, 0.0), DVec3::new(0.0, 6.0, 0.0));
    let before = w.pose(body).unwrap();
    assert!(w.set_body_payload(body, Payload::point(Kilograms::new(m), x), v_in));
    let after = w.pose(body).unwrap();
    assert!((after.position - before.position).length() < 1e-12, "{after:?} {before:?}");
    w.step();
    let (pose, (v, omega)) = (w.pose(body).unwrap(), w.velocity(body).unwrap());
    let load = pose.transform_point(x);
    let centre = (pose.position * big + load * m) / (big + m);
    let p = (v + omega.cross(centre - pose.position)) * (big + m);
    assert!((p - v_in * m).length() < 1e-9 * 12.0, "momentum {p}");
    // The pair's inertia about its centre: the cube's own (isotropic) and each part's parallel-axis term.
    let shift = |d: DVec3, mass: f64| (DMat3::IDENTITY * d.length_squared() - kn_body::spatial::outer(d, d)) * mass;
    let inertia = DMat3::IDENTITY * i_own + shift(pose.position - centre, big) + shift(load - centre, m);
    let l = inertia * omega;
    let expected = (x - x * (m / (big + m))).cross(v_in * m);
    assert!((l - expected).length() < 1e-6 * expected.length(), "angular momentum {l} against {expected}");
    // Dropped where it is, moving with the body: its velocity is the body's at the load's centre.
    let (v0, w0) = w.velocity(body).unwrap();
    let pose = w.pose(body).unwrap();
    let there = v0 + w0.cross(pose.transform_point(x) - pose.position);
    assert!(w.set_body_payload(body, Payload::NONE, there));
    assert_eq!(w.body_payload(body), None);
    let (v1, w1) = w.velocity(body).unwrap();
    assert!((v1 - v0).length() < 1e-12 && (w1 - w0).length() < 1e-12, "{v1} {w1} against {v0} {w0}");
}

/// A 0.2 m steel cube hinged about z at its own centre, carrying 3 kg 0.5 m out along x: the load's weight turns it
/// at `α = m g r / (I + m r²)` (Meriam and Kraige, section 6/4, rotation about a fixed axis), read from its turn
/// rate after one step from rest, `α h`, to 1e-3 (the lever turns by `α h² / 2` over the step). A load passed in at
/// rest takes no momentum, so nothing else moves it.
#[test]
fn a_load_off_centre_turns_its_body_by_its_weight() {
    let mut w = World::default();
    let at = DVec3::new(0.0, 3.0, 0.0);
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(at + DVec3::Z)));
    let post = post.unwrap();
    let (body, _, i_own) = cube(&mut w, at);
    w.add_joint(post, body, &joint_here(&w, JointKind::Hinge { limits: None }, post, body, at, DVec3::Z)).unwrap();
    let (m, r) = (3.0, 0.5);
    assert!(w.set_body_payload(body, Payload::point(Kilograms::new(m), DVec3::X * r), DVec3::ZERO));
    w.step();
    let g = -w.settings().gravity.y;
    let h = w.settings().step.value();
    let alpha = m * g * r / (i_own + m * r * r);
    let (_, omega) = w.velocity(body).unwrap();
    assert!((omega.z + alpha * h).abs() < 1e-3 * alpha * h, "turn rate {} against {}", omega.z, -alpha * h);
}
