//! External rows on shafts in ratio couplings (issue #114): a spring, a stop, a one-way row and a rigid clutch, each
//! against its hand calculation. The shafts are leaf hinges about x on one fixed housing, in no gravity, each a body of
//! a given moment of inertia about its axis, as a driveline's are (`machines-drivetrain.md` §1.1).

use kn_math::DVec3;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, NewtonMeterSecondsPerRadian, NewtonMeters};

use crate::{
    BodyDesc, BodyId, CouplingDesc, Drive, ExternalKind, JointDesc, JointId, JointKind, JointMotion, MassProperties,
    Material, Pose, RowSide, Settings, Shape, World,
};

/// A housing in a world with no gravity, and shafts of the given moments of inertia hinged to it, at rest.
fn shafts<const N: usize>(inertias: [f64; N]) -> (World, [JointId; N]) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let housing = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::ZERO));
    let housing: BodyId = w.add_body(&housing).unwrap();
    let joints = core::array::from_fn(|k| {
        let inertia = inertias[k];
        let at = DVec3::new(0.0, 2.0 + f64::from(u32::try_from(k).unwrap()), 0.0);
        let mass = MassProperties {
            mass: Kilograms::new(1.0),
            inertia: [inertia, 0.5 * inertia + 0.01, 0.5 * inertia + 0.01].map(KilogramMetersSquared::new),
            volume: CubicMeters::new(1e-3),
        };
        let shape = Shape::Sphere { radius: Meters::new(0.05) };
        let body = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at)).with_mass(mass)).unwrap();
        let mut joint = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
        joint.anchor_parent = at;
        w.add_joint(housing, body, &joint).unwrap()
    });
    (w, joints)
}

/// A hinge's angle and rate.
fn motion(w: &World, j: JointId) -> (f64, f64) {
    let Some(JointMotion::Turning { angle, rate }) = w.joint_motion(j) else { panic!("not a hinge") };
    (angle.value(), rate.value())
}

/// A steady torque on a joint.
fn torque(t: f64) -> Drive {
    Drive::Torque { torque: NewtonMeters::new(t), damping: NewtonMeterSecondsPerRadian::new(0.0) }
}

/// A shaft's coordinate as a row's side, times `ratio`.
fn side(joint: JointId, ratio: f64) -> RowSide {
    RowSide::Joint { joint, j: DVec3::X * ratio }
}

/// A spring of `k` = 100 N·m/rad and `c` = 1 N·m·s/rad from shaft `a` to shaft `b` (0.05 kg·m²), `a` (0.01 kg·m²)
/// geared 1:14.8 to a third shaft (0.01 kg·m²), 10 N·m on `a`. The row's position is the twist the hinges' angles give,
/// `θa − θb`, at every step, to 1e-12: before #114 it read 0.0856 rad of a 0.0833 rad twist after 0.3 s, and the gap
/// grew. The train settles to `α = τ / (I_a + I_c / 14.8² + I_b)` and the spring carries `I_b α` (Newton), to 1e-9; its
/// twist is that over `k` to 1e-3, the coupling's projection moving `a` by its share of each substep's correction,
/// which the damper reads as a rate the angles do not show.
#[test]
fn a_spring_from_a_coupled_shaft_reads_the_hinges_twist() {
    let (ia, ic, ib) = (0.01, 0.01, 0.05);
    let (mut w, [a, c, b]) = shafts([ia, ic, ib]);
    w.add_coupling(&CouplingDesc { terms: vec![(a, 1.0), (c, 14.8)] }).unwrap();
    w.set_joint_drive(a, torque(10.0));
    let (k, damping) = (100.0, 1.0);
    let kind =
        ExternalKind::Compliant { stiffness: k, damping, position: 0.0, least: f64::NEG_INFINITY, most: f64::INFINITY };
    let row = w.add_external_row(&[side(a, 1.0), side(b, -1.0)], kind).unwrap();
    let h = w.settings().step.value();
    let mut alpha = 0.0;
    for n in 0..480 {
        let was = motion(&w, b).1;
        w.step();
        let twist = motion(&w, a).0 - motion(&w, b).0;
        let position = w.external_row_position(row).unwrap();
        assert!((position - twist).abs() < 1e-12, "step {n}: the row reads {position}, the hinges {twist}");
        alpha = (motion(&w, b).1 - was) / h;
    }
    let want = 10.0 / (ia + ic / (14.8 * 14.8) + ib);
    assert!((alpha / want - 1.0).abs() < 1e-9, "α {alpha} against {want}");
    let force = -w.external_row_force(row).unwrap();
    assert!((force / (ib * want) - 1.0).abs() < 1e-9, "the spring carries {force} against {}", ib * want);
    let twist = w.external_row_position(row).unwrap();
    assert!((twist * k / force - 1.0).abs() < 1e-3, "twist {twist} against {}", force / k);
}

/// The reproduction in #114 (decisions §207): two shafts of 0.01 kg·m² geared 10:270, 10 N·m on the first, a stop on
/// the second at −0.5 rad. A lossless train multiplies the torque by its ratio, 270 N·m at the stop (Shigley's
/// *Mechanical Engineering Design*, 10th ed., eq. 13-29), and the train stands still there. The stop is a `Unilateral`
/// row of gap 0.5 rad, carried by the solver, and then a one-way row on `−gap / h`, its gap measured from the hinge's
/// angle each step. It holds 270 N·m to 1e-9 at every step from the second after the strike (the first still carries
/// the strike's last 6e-6), or the fifth as the one-way row (its gap read once a step, it takes the strike over two),
/// the shaft at −0.5 rad within 1e-9 and still, and never past it by more than 1e-8 rad (the one-way row's strike, the
/// solve's rounding of a 10.8 kN·m impulse through 27:1). Before, the `Unilateral` stop never held (the coupling's
/// projection took the shaft 0.47 rad past it at once), and the one-way row swung between 0 and 566 N·m.
#[test]
fn a_stop_on_a_coupled_shaft_holds_the_trains_torque_every_step() {
    for one_way in [false, true] {
        let (mut w, [a, b]) = shafts([0.01, 0.01]);
        w.add_coupling(&CouplingDesc { terms: vec![(a, 10.0), (b, 270.0)] }).unwrap();
        w.set_joint_drive(a, torque(10.0));
        let h = w.settings().step.value();
        let kind =
            |gap: f64| if one_way { ExternalKind::OneWay { rate: -gap / h } } else { ExternalKind::Unilateral { gap } };
        let row = w.add_external_row(&[side(b, 1.0)], kind(0.5)).unwrap();
        let mut held = None;
        // The one-way row reads its gap once a step: it takes the strike over two steps and settles in three more.
        let settles = if one_way { 4 } else { 1 };
        for n in 0..480 {
            if one_way {
                w.set_external_row(row, kind(motion(&w, b).0 + 0.5));
            }
            w.step();
            let (angle, rate) = motion(&w, b);
            let force = w.external_row_force(row).unwrap();
            assert!(angle > -0.5 - 1e-8, "one-way {one_way}, step {n}: the shaft at {angle}, past its stop");
            match held {
                None if force > 0.0 => held = Some(n),
                Some(first) if n > first + settles => {
                    assert!((force / 270.0 - 1.0).abs() < 1e-9, "one-way {one_way}, step {n}: the stop holds {force}");
                    assert!(
                        (angle + 0.5).abs() < 1e-9 && rate.abs() < 1e-6,
                        "one-way {one_way}, step {n}: {angle}, {rate}"
                    );
                }
                _ => {}
            }
        }
        assert!(held.is_some_and(|n| n < 240), "one-way {one_way}: the stop was reached at {held:?}");
    }
}

/// A three-stage train (10:30 a stage, 27:1 in all, as `gear_train_holds_its_ratio_and_multiplies_torque`) on four
/// shafts of 0.01 kg·m², 10 N·m in, its output stopped at −0.5 rad by a `Unilateral` row instead of the hinge's own
/// limit: it holds 270 N·m there at every step from the second after the strike, the output still at −0.5 rad (to 1e-9), the input at the
/// train's ratio of it. Before #114 this train diverged within 20 steps of reaching the stop (decisions §207).
#[test]
fn a_stop_on_a_three_stage_trains_output_holds_it() {
    let (mut w, shafts) = shafts([0.01; 4]);
    for pair in shafts.windows(2) {
        w.add_coupling(&CouplingDesc { terms: vec![(pair[0], 10.0), (pair[1], 30.0)] }).unwrap();
    }
    w.set_joint_drive(shafts[0], torque(10.0));
    let out = shafts[3];
    let row = w.add_external_row(&[side(out, 1.0)], ExternalKind::Unilateral { gap: 0.5 }).unwrap();
    let mut held = None;
    for n in 0..720 {
        w.step();
        let force = w.external_row_force(row).unwrap();
        let (angle, rate) = motion(&w, out);
        match held {
            None if force > 0.0 => held = Some(n),
            Some(first) if n > first + 1 => {
                assert!((force / 270.0 - 1.0).abs() < 1e-9, "step {n}: the stop holds {force}");
                assert!((angle + 0.5).abs() < 1e-9 && rate.abs() < 1e-6, "step {n}: the output at {angle}, {rate}");
                let input = motion(&w, shafts[0]).0;
                assert!((input / angle + 27.0).abs() < 1e-6, "step {n}: the input at {input}");
            }
            _ => {}
        }
    }
    assert!(held.is_some(), "the stop was never reached");
}

/// A rigid clutch (a bounded row of cap 1e12 N·m, `2 ωa − ωb = 0`) from a driven shaft `a` (0.01 kg·m², 10 N·m) to a
/// shaft `b` (0.05 kg·m²) geared 1:3 to a third (0.02 kg·m²): the train accelerates at `α_b = τ / (I_a / 2 + 2 I_bc)`,
/// `I_bc = I_b + I_c / 9`, its power `τ ωa` all the shafts' kinetic energy's rate (to 1e-9), and the angles keep the clutch's ratio, `2 θa − θb` within 1e-8 rad over 1 s.
/// Before #114 they drifted apart by about the free motion's curvature each step, 8.4 mrad in that second (12.5 rad
/// on the power split's sun, decisions §212), the rates exact.
#[test]
fn a_rigid_clutch_under_load_keeps_the_angles_at_its_ratio() {
    let (ia, ib, ic) = (0.01, 0.05, 0.02);
    let (mut w, [a, b, c]) = shafts([ia, ib, ic]);
    w.add_coupling(&CouplingDesc { terms: vec![(b, 1.0), (c, 3.0)] }).unwrap();
    w.set_joint_drive(a, torque(10.0));
    let kind = ExternalKind::Bounded { cap: 1e12, slope: 0.0, rate: 0.0 };
    w.add_external_row(&[side(a, 2.0), side(b, -1.0)], kind).unwrap();
    let h = w.settings().step.value();
    let want = 10.0 / (ia / 2.0 + 2.0 * (ib + ic / 9.0));
    for n in 0..240 {
        let was = motion(&w, b).1;
        w.step();
        let (qa, qb) = (motion(&w, a).0, motion(&w, b).0);
        assert!((2.0 * qa - qb).abs() < 1e-8, "step {n}: 2θa − θb = {}", 2.0 * qa - qb);
        let alpha = (motion(&w, b).1 - was) / h;
        assert!((alpha / want - 1.0).abs() < 1e-9, "step {n}: α {alpha} against {want}");
    }
}
