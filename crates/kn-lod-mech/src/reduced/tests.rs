//! A bed on four trailing arms with stub axles, whose reduced tree a hand calculation gives.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, Compliance, JointDesc, JointFriction, JointKind, Material, Pose, Settings, Shape, World,
};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian, Newtons, Radians};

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
        wheels.push(Wheel { hub: w.add_joint(stub, drum, &turns).unwrap(), radius: Meters::new(0.08) });
        arms.push(arm);
    }
    (w, Vehicle { frame, wheels, held: Vec::new() }, arms)
}

/// Each arm's travel has the stiffness `k / L²` of its torsion spring where the arm is level (`z = L sin θ`, the
/// spring's work `k (θ₀ − θ)` a radian), its damping `c / L²`, the push `k (θ₀ − θ) / (L cos θ)` elsewhere, a third of
/// the arm's mass as its load (`m/4 + I/L²`, its stub axle's turn with it) and the rest of its half weight as a force.
/// The point its wheel stands on goes ahead by `tan θ − r / (L cos θ)` a metre up: a brake on the arm pulls the bed
/// down over it.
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
            let (at, tan) = (s.path.at(z - 0.2), turn.tan());
            assert!((at.strays.x - tan).abs() < 1e-3 && at.strays.y.abs() < 1e-9, "{at:?} at {z}");
            assert!((at.lean.z + turn).abs() < 1e-4 && (at.spin.z + 1.0 / (LONG * turn.cos())).abs() < 1e-3, "{at:?}");
        }
        assert!((s.load - load).abs() < 1e-9, "{} against {load} kg", s.load);
        assert!((s.lean - DVec3::Y * (0.5 * mass - load)).length() < 1e-9);
    }
}

/// The bed held still over the road by its middle, its wheels hanging, each pulled back by 1 kN at the road with its
/// drum locked to its arm as a brake would. Whole and reduced its arms come to stand alike, a centimetre off where they
/// hang without: a slide that had its hinge's way alone and not the brake's turn would fall a third short.
#[test]
fn a_brake_moves_a_reduced_arm_as_the_whole_one() {
    let stands = |reduced: bool, pull: f64| {
        let (mut w, vehicle, _) = bed();
        let anchor = w
            .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::Y * 3.0)))
            .unwrap();
        let hold = JointDesc::new(JointKind::Fixed, DVec3::Y * -2.2, DVec3::ZERO, DVec3::X);
        w.add_joint(anchor, vehicle.frame, &hold).unwrap();
        for wheel in &vehicle.wheels {
            let torque = NewtonMeters::new(5_000.0);
            let friction = JointFriction { torque, force: Newtons::new(0.0) };
            assert!(w.set_joint_friction(wheel.hub, friction));
        }
        let drums: Vec<BodyId> = vehicle.wheels.iter().map(|v| w.joint_bodies(v.hub).unwrap().1).collect();
        for _ in 0..960 {
            w.step();
        }
        let mut tree = ReducedTree::of(&w, &vehicle).unwrap();
        if reduced {
            tree.reduce(&mut w).unwrap();
        }
        for _ in 0..1_440 {
            for d in &drums {
                let at = w.pose(*d).unwrap().position - DVec3::Y * 0.08;
                w.apply_force(*d, DVec3::X * -pull, at);
            }
            if reduced {
                tree.drive(&mut w);
            }
            w.step();
        }
        w.pose(drums[0]).unwrap().position.y
    };
    let [hangs, whole, reduced] = [stands(false, 0.0), stands(false, 1_000.0), stands(true, 1_000.0)];
    println!("hangs at {hangs:.4} m, braked {whole:.4}, reduced {reduced:.4}");
    assert!(
        (whole - hangs).abs() > 5e-3 && (reduced - whole).abs() < 0.03 * (whole - hangs).abs(),
        "{hangs} {whole} {reduced}"
    );
}
