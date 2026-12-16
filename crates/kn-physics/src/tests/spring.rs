//! A joint's own spring, undamped: it should ring, not lose its energy to the integrator (#71).

use kn_math::DVec3;

use super::joint_here;
use crate::{BodyDesc, Compliance, JointKind, Material, Pose, Settings, Shape, World};

/// The issue's disc: a 0.1 m steel disc, 40 mm thick (I = ½ m r² ≈ 0.0493 kg m²), on an undamped 50 N·m/rad hinge
/// spring to a fixed anchor (ω = 31.8 rad/s), no gravity, started at 60 rad/s at the spring's rest (89 J). An
/// undamped linear spring keeps `½ I θ̇² + ½ k θ²`: at every step of 2 s (ten periods) it stays within 1 % of its
/// start. Backward Euler on the spring damps it at `ζ = h ω / 2`, about 0.066 at 240 Hz, and loses nearly all of it
/// (Hairer, Lubich and Wanner, *Geometric Numerical Integration*, 2nd ed., 2006, section VI.3).
#[test]
fn an_undamped_joint_spring_keeps_its_energy() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let anchor =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::IDENTITY)).unwrap();
    let shape = Shape::Cylinder { half_length: kn_units::Meters::new(0.02), radius: kn_units::Meters::new(0.1) };
    let mass = Material::STEEL.density.value() * shape.volume().value();
    let inertia = 0.5 * mass * 0.1 * 0.1;
    let (k, rate) = (50.0, 60.0);
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.3, 0.0, 0.0)));
    desc.angular_velocity = DVec3::X * rate;
    let disc = w.add_body(&desc).unwrap();
    w.ignore_contacts(anchor, disc);
    let spring = Compliance { angular_stiffness: kn_units::NewtonMetersPerRadian::new(k), ..Compliance::default() };
    let hinge = joint_here(&w, JointKind::Hinge { limits: None }, anchor, disc, DVec3::new(0.3, 0.0, 0.0), DVec3::X)
        .with_compliance(spring);
    w.add_joint(anchor, disc, &hinge).unwrap();
    let start = 0.5 * inertia * rate * rate;
    let (mut angle, mut was) = (0.0_f64, 0.0_f64);
    let mut worst: f64 = 0.0;
    for step in 0..480 {
        w.step();
        let up = w.pose(disc).unwrap().rotation * DVec3::Y;
        let now = up.z.atan2(up.y);
        let mut turn = now - was;
        if turn > std::f64::consts::PI {
            turn -= std::f64::consts::TAU;
        } else if turn < -std::f64::consts::PI {
            turn += std::f64::consts::TAU;
        }
        (angle, was) = (angle + turn, now);
        let om = w.velocity(disc).unwrap().1.x;
        let energy = 0.5 * inertia * om * om + 0.5 * k * angle * angle;
        worst = worst.max((energy / start - 1.0).abs());
        assert!((energy / start - 1.0).abs() < 0.01, "step {step}: energy {energy:.3} J of {start:.3} J");
    }
    eprintln!("undamped spring: worst energy change {worst:.3e}");
}
