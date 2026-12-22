//! A bed on four trailing arms with stub axles, whose reduced tree a hand calculation gives.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, Compliance, JointDesc, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, Radians};

use super::{ReducedTree, Vehicle, Wheel};

/// The arms' length between their hinges, their section, their torsion springs' stiffness, damping and wind-up level.
const LONG: f64 = 0.5;
const SECTION: f64 = 0.06;
const STIFF: f64 = 12_000.0;
const DAMP: f64 = 300.0;
const WOUND: f64 = 0.35;

/// A 1.6 t steel bed on four arms trailing from hinges under it, each sprung by a torsion bar wound up `WOUND` where it
/// is level, a drum turning on the stub axle welded to its end; and the arms.
fn bed() -> (World, Vehicle, Vec<BodyId>) {
    let mut w = World::new(Settings::default());
    let add = |w: &mut World, size: DVec3, at: DVec3| {
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::new(at, DQuat::IDENTITY))).unwrap()
    };
    let frame = add(&mut w, DVec3::new(2.6, 0.06, 1.3), DVec3::new(0.0, 0.8, 0.0));
    let (mut arms, mut wheels) = (Vec::new(), Vec::new());
    for (x, z) in [(1.2, 0.8), (1.2, -0.8), (-0.6, 0.8), (-0.6, -0.8)] {
        let hinge = DVec3::new(x, 0.6, z);
        let end = hinge - DVec3::X * LONG;
        let arm = add(&mut w, DVec3::new(LONG, SECTION, SECTION), hinge - DVec3::X * 0.5 * LONG);
        let stub = add(&mut w, DVec3::splat(SECTION), end);
        let drum = add(&mut w, DVec3::splat(0.16), end + DVec3::Z * z.signum() * 0.15);
        let at = |b: BodyId, p: DVec3| p - w.pose(b).unwrap().position;
        let kind = JointKind::Hinge { limits: Some([Radians::new(-0.6), Radians::new(0.9)]) };
        let mut held = JointDesc::new(kind, at(frame, hinge), at(arm, hinge), DVec3::NEG_Z);
        // Its spring is at rest where the arm hangs `WOUND` below level.
        held.frame_child = DQuat::from_rotation_z(-WOUND) * held.frame_child;
        held.compliance = Compliance {
            angular_stiffness: NewtonMetersPerRadian::new(STIFF),
            angular_damping: NewtonMeterSecondsPerRadian::new(DAMP),
            ..Compliance::default()
        };
        let welded = JointDesc::new(JointKind::Fixed, at(arm, end), DVec3::ZERO, DVec3::X);
        let turns = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, at(drum, end), DVec3::Z);
        w.add_joint(arm, stub, &welded).unwrap();
        w.add_joint(frame, arm, &held).unwrap();
        wheels.push(Wheel {
            hub: w.add_joint(stub, drum, &turns).unwrap(),
            radius: Meters::new(0.08),
            crown: Meters::new(0.0),
        });
        arms.push(arm);
    }
    (w, Vehicle { frame, wheels, held: Vec::new() }, arms)
}

/// Each arm's travel has the stiffness `k / L²` of its torsion spring where the arm is level (`z = L sin θ`, the
/// spring's work `k (θ₀ − θ)` a radian), its damping `c / L²`, the push `k (θ₀ − θ) / (L cos θ)` elsewhere, a third of
/// the arm's mass as its load (`m/4 + I/L²`, its stub axle's turn with it) and the rest of its half weight as a force.
#[test]
fn a_trailing_arms_travel_is_the_hand_calculations() {
    let (world, vehicle, arms) = bed();
    let tree = ReducedTree::of(&world, &vehicle).unwrap();
    assert_eq!(tree.spared(), arms);
    let density = Material::STEEL.density.value();
    let mass = density * LONG * SECTION * SECTION;
    let stub = density * SECTION * SECTION * SECTION * SECTION * SECTION / 6.0;
    let load = mass / 4.0 + (mass * (LONG * LONG + SECTION * SECTION) / 12.0 + stub) / (LONG * LONG);
    for s in &tree.struts {
        assert!((s.stiffness * LONG * LONG / STIFF - 1.0).abs() < 1e-6, "{} N/m", s.stiffness);
        assert!((s.damping * LONG * LONG / DAMP - 1.0).abs() < 1e-9 && (s.axis - DVec3::Y).length() < 1e-9);
        for z in [-0.15_f64, -0.05, 0.0, 0.1, 0.2] {
            let turn = (z / LONG).asin();
            let push = -STIFF * (WOUND + turn) / (LONG * turn.cos());
            let got = s.push.at(z - 0.2);
            assert!((got / push - 1.0).abs() < 1e-3, "{got} against {push} N at {z}");
        }
        assert!((s.load - load).abs() < 1e-9, "{} against {load} kg", s.load);
        assert!((s.lean - DVec3::Y * (0.5 * mass - load)).length() < 1e-9);
    }
}
