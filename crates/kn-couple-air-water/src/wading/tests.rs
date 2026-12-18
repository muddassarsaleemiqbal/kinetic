//! An engine drowning in a river against hand calculations, and its snorkel keeping it dry.

use kn_flood::hydrolock::buckling;
use kn_flood::{Cylinder, Intake};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, Drive, JointDesc, JointId, JointKind, JointMotion, MassProperties, Material, Pose, Settings, Shape, World,
};
use kn_units::{
    CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared,
    MetersToFourth, NewtonMeterSecondsPerRadian, NewtonMeters, Pascals,
};

use super::EngineIntake;

/// The flywheel's polar moment, kg·m².
const FLYWHEEL: f64 = 0.5;
/// The drive's torque, N·m.
const TORQUE: f64 = 50.0;
/// Its speed let go at, rad/s.
const SPIN: f64 = 10.0;
/// Fresh water and gravity.
const WATER: (f64, f64) = (1000.0, 9.80665);

/// A four-cylinder's cylinder: 80 mm bore and stroke, a 140 mm rod, 10:1 (0.402 L swept, 44.68 mL clearance).
fn cylinder() -> Cylinder {
    Cylinder { bore: Meters::new(0.08), stroke: Meters::new(0.08), rod: Meters::new(0.14), compression: 10.0 }
}

/// A steel rod 15 by 8 mm in section, 140 mm long: Euler's `π² E I / L²` = 67.7 kN.
fn rod_limit() -> kn_units::Newtons {
    let second = MetersToFourth::new(0.015 * 0.008_f64.powi(3) / 12.0);
    buckling(Pascals::new(2.1e11), second, Meters::new(0.14))
}

/// A fixed frame at the origin and a flywheel on a hinge about `x` through it, driven at `TORQUE` from `SPIN`, its
/// intake's 20 mm mouth at `mouth` on the frame with no trap. No gravity on the bodies.
fn engine(mouth: DVec3) -> (World, EngineIntake, JointId) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let frame =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::at(DVec3::ZERO))).unwrap();
    let shape = Shape::Cylinder { half_length: Meters::new(0.05), radius: Meters::new(0.2) };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::ZERO));
    desc.mass = Some(MassProperties {
        mass: Kilograms::new(25.0),
        inertia: [FLYWHEEL, FLYWHEEL / 2.0, FLYWHEEL / 2.0].map(KilogramMetersSquared::new),
        volume: shape.volume(),
    });
    desc.angular_velocity = DVec3::X * SPIN;
    let fly = w.add_body(&desc).unwrap();
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    let crank = w.add_joint(frame, fly, &hinge).unwrap();
    let drive = Drive::Torque { torque: NewtonMeters::new(TORQUE), damping: NewtonMeterSecondsPerRadian::new(0.0) };
    w.set_joint_drive(crank, drive);
    let intake = Intake::round(mouth, Meters::new(0.02));
    let engine = EngineIntake::new((frame, crank), intake, CubicMeters::new(0.0), (cylinder(), 4), rod_limit());
    (w, engine, crank)
}

fn water() -> (KilogramsPerCubicMeter, MetersPerSecondSquared) {
    (KilogramsPerCubicMeter::new(WATER.0), MetersPerSecondSquared::new(WATER.1))
}

/// The crank's angle and rate.
fn crank_at(w: &World, crank: JointId) -> (f64, f64) {
    match w.joint_motion(crank) {
        Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
        _ => (f64::NAN, f64::NAN),
    }
}

/// HYDW-10 on the crank: the mouth 0.2 m under a still river takes in a steady `Q` (the orifice law, checked in
/// `kn-flood`) from the start. The crank, `θ = 10 t + 50 t²` under 50 N·m on 0.5 kg·m², ends the third cylinder's
/// intake stroke at `π` after 0.1699 s by hand; it draws `Q` over the steps up to the one that sees it pass, within two
/// steps' worth, more than its 44.68 mL clearance, so it locks, and the crank stops `π − θ_s` on, at `2π − θ_s`, within
/// 1 mrad, and stays. Held there the rod carries `cylinder.rod_force(50 N·m, θ_s)`; but the flywheel met the water at
/// `√(10² + 2·100·(2π − θ_s))` rad/s, and stopping that in one step of `1/240` s takes `I ω/h` N·m, many times what
/// bends a 67.7 kN rod.
#[test]
fn hydw_10_water_at_the_intake_stops_the_crank_and_bends_a_rod() {
    let (mut w, mut engine, crank) = engine(DVec3::Y * -0.2);
    let pose = (DVec3::ZERO, DQuat::IDENTITY);
    let q = engine.intake.inflow(pose, Meters::new(0.0), Pascals::new(0.0), water()).value();
    let h = w.settings().step.value();
    let crossing = (-SPIN + (SPIN * SPIN + 4.0 * 50.0 * core::f64::consts::PI).sqrt()) / 100.0;
    assert!((crossing - 0.1699).abs() < 1e-4, "{crossing}");
    for _ in 0..240 {
        assert!(engine.sample(&mut w, &|_| Meters::new(0.0), Pascals::new(0.0), water()));
        w.step();
    }
    let lock = engine.lock().expect("locked");
    assert_eq!(lock.cylinder, 2);
    let drawn = lock.water.value();
    assert!(drawn >= q * crossing && drawn - q * crossing <= 2.0 * q * h, "{drawn} against {}", q * crossing);
    assert!(drawn > engine.cylinder.clearance().value());
    let before = engine.cylinder.stop(lock.water).unwrap().value();
    let at = 2.0 * core::f64::consts::PI - before;
    assert!((lock.at.value() - at).abs() < 1e-9, "{}", lock.at.value());
    let (angle, rate) = crank_at(&w, crank);
    assert!((angle - at).abs() < 1e-3 && rate.abs() < 1e-6, "at {angle} turning {rate}");
    let held = engine.cylinder.rod_force(NewtonMeters::new(TORQUE), lock.before).value();
    assert!((lock.rod.value() / held - 1.0).abs() < 0.01, "{} against {held}", lock.rod.value());
    let impact = (SPIN * SPIN + 2.0 * (TORQUE / FLYWHEEL) * at).sqrt();
    let blow = engine.cylinder.rod_force(NewtonMeters::new(FLYWHEEL * impact / h), lock.before).value();
    assert!(blow > 3.0 * rod_limit().value() && lock.bent, "{blow} N against {}", rod_limit().value());
}

/// A snorkel's mouth 1 m above the river takes in nothing: after 2 s the engine still turns, nothing held or waiting.
#[test]
fn a_snorkel_above_the_water_keeps_the_engine_turning() {
    let (mut w, mut engine, crank) = engine(DVec3::Y);
    for _ in 0..480 {
        assert!(engine.sample(&mut w, &|_| Meters::new(0.0), Pascals::new(0.0), water()));
        w.step();
    }
    assert!(engine.lock().is_none());
    assert!(engine.induction.held().value().abs() < f64::EPSILON);
    assert!(engine.induction.waiting().value().abs() < f64::EPSILON);
    let (angle, rate) = crank_at(&w, crank);
    let by_hand = SPIN + TORQUE / FLYWHEEL * 2.0;
    assert!((rate / by_hand - 1.0).abs() < 1e-6 && angle > 4.0 * core::f64::consts::PI, "{angle} at {rate}");
}
