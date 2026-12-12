//! Contacts found once every few steps (`Settings::detect_steps`), with a speculative margin for the span's motion,
//! and sooner when a body leaves the bounds that margin gave it.

use kn_math::DVec3;
use kn_units::Meters;

use crate::{BodyDesc, Material, Pose, Settings, Shape, World};

/// A 0.1 m steel ball at rest 0.1 m in front of a fixed steel plate 5 mm thick, in no gravity, pushed toward it in the
/// second step of a four-step span to 20 m/s (8.3 cm a step: it cannot pass the plate in the step it is pushed). Its
/// contacts were found at rest, so the span's margin did not reach the plate; by the next scheduled search it would be
/// 0.25 m on, through the plate. It leaves its bounds after the push, its contacts are found again before the next
/// step is solved, and it stops on the plate's near face, as it does with contacts found every step.
#[test]
fn a_body_sped_up_between_detections_does_not_tunnel() {
    for every in [4, 1] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, detect_steps: every, ..Settings::default() });
        let plate = Shape::cuboid(DVec3::new(0.005, 1.0, 1.0));
        w.add_body(&BodyDesc::fixed(plate, Material::STEEL, Pose::at(DVec3::X * 0.2025))).unwrap();
        let ball = Shape::Sphere { radius: Meters::new(0.05) };
        let ball = w.add_body(&BodyDesc::dynamic(ball, Material::STEEL, Pose::at(DVec3::X * 0.05))).unwrap();
        w.step();
        let mass = Material::STEEL.density.value() * 4.0 / 3.0 * core::f64::consts::PI * 0.05_f64.powi(3);
        let h = w.settings().step.value();
        w.apply_force(ball, DVec3::X * (mass * 20.0 / h), w.pose(ball).unwrap().position);
        for _ in 0..40 {
            w.step();
        }
        let x = w.pose(ball).unwrap().position.x;
        assert!(x < 0.2 - 0.05 + 1e-3, "every {every}: the ball's centre is at {x} m, the plate's face at 0.2");
        assert_eq!(w.faults(), 0);
    }
}
