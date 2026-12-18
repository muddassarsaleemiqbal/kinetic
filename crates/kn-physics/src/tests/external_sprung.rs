//! A spring row and a series row on a link of a tree whose joint is itself sprung and damped (a wheel's tyre under a
//! sprung, damped suspension), against their hand calculation.

use kn_math::DVec3;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Meters, NewtonSecondsPerMeter, NewtonsPerMeter};

use crate::{
    BodyDesc, BodyId, Compliance, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, JointMotion,
    MassProperties, Material, Pose, RowSide, Settings, Shape, World,
};

/// A 25 kg block hangs from a fixed post on a vertical slider with a spring of `k_s` = 21 kN/m and a damper of
/// `c` = 1.7 kN·s/m (a quarter car's suspension, ζ ≈ 0.3 on the block), the spring at its rest length where the block
/// starts, and stands on a compliant row of `k_r` = 266 kN/m along y through its centre (a tyre's vertical spring),
/// set once. Kept awake, it settles where the two springs share its weight, `m g / (k_r + k_s)` = 0.854 mm down, and
/// stays there: from 5 s to 10 s it moves less than 1e-12 m, the row's position follows its travel to 1e-9 and its
/// force is `k_r` times it.
///
/// Its rest is short of the hand calculation by the free motion's own error, which the test bounds: the slider's spring
/// is read along the free motion's path (`kn-articulation`, `dynamics.rs`, `compliance`), which falls `½ h² A` from
/// the substep's start before the row's impulse takes it back, `A` the free acceleration under the weight the spring
/// does not hold; read at the Runge-Kutta stages, that is `k_s h² |A| / 6` more spring force, 0.43 N, so the rest is
/// up to that force over the springs, 1.5 µm, high. The rate the block keeps, still, is under the free motion's
/// curvature over a substep, `h² k_s |A| / M` with `M` the slider's inertia with its armature `h c + ¼ h² k_s`.
///
/// Three faults put it wrong. The row's travel through the free motion was read by the trapezoid rule on the block's
/// velocities at the substep's start and the free motion's end, though the damped joint's free motion curves: 2.1 µm a
/// substep short of where the block went, though it stood still, so the row drifted 3.7 mm from the block in 10 s.
/// The slider's damper was read at each Runge-Kutta stage's rate besides its armature `h c`, so that it weighed the
/// block's fall as `m + 3/2 h c` against the `m + h c` the row's impulses met: the block rested 9 % high, moving at
/// 0.5 mm/s in a still position.
/// The block of these tests: `m` = 25 kg on a vertical slider below a fixed post, with a spring of `k_s` = 21 kN/m and
/// a damper of `c` = 1.7 kN·s/m (a quarter car's suspension, ζ ≈ 0.3 on the block), the spring at its rest length where
/// the block starts, standing on a row of `kind` along y through its centre: the world, the block, its start, the
/// slider and the row.
fn hung(kind: ExternalKind) -> (World, BodyId, DVec3, JointId, ExternalRowId) {
    let mut w = World::new(Settings::default());
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let post = w.add_body(&BodyDesc::fixed(shape, Material::STEEL, Pose::at(DVec3::Y))).unwrap();
    let mass = MassProperties {
        mass: Kilograms::new(M),
        inertia: [KilogramMetersSquared::new(1.0); 3],
        volume: CubicMeters::new(shape.volume().value()),
    };
    let start = DVec3::Y * 0.5;
    let block = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start)).with_mass(mass)).unwrap();
    w.set_group(post, 1);
    w.set_group(block, 1);
    let suspension = Compliance {
        linear_stiffness: NewtonsPerMeter::new(K_S),
        linear_damping: NewtonSecondsPerMeter::new(C),
        ..Compliance::default()
    };
    let slider = JointKind::Slider { limits: Some([Meters::new(-0.3), Meters::new(0.3)]) };
    let joint = JointDesc::new(slider, DVec3::Y * -0.5, DVec3::ZERO, DVec3::Y).with_compliance(suspension);
    let joint = w.add_joint(post, block, &joint).unwrap();
    let side = RowSide::Body { body: block, force: DVec3::Y, point: start, moment: DVec3::ZERO };
    let row = w.add_external_row(&[side], kind).unwrap();
    (w, block, start, joint, row)
}

/// The block's mass, its slider's spring and damper, and the row's stiffness: a quarter car's (Gillespie,
/// *Fundamentals of Vehicle Dynamics*, 1992, ch. 5) on a tyre's vertical spring.
const M: f64 = 25.0;
const K_S: f64 = 21e3;
const C: f64 = 1700.0;
const K_R: f64 = 266e3;

/// Steps the world `n` times, keeping `block` awake.
fn run(w: &mut World, block: BodyId, n: usize) {
    for _ in 0..n {
        w.wake(block);
        w.step();
    }
}

/// Where the block should rest, `−m g / (k_r + k_s)`, and how far high the free motion may leave it: the slider's
/// spring is read along the free motion's path (`kn-articulation`, `dynamics.rs`, `compliance`), which falls `½ h² A`
/// from the substep's start before the row's impulse takes it back, `A` the free acceleration under the weight the
/// spring does not hold, `M` the slider's inertia with its armature `h c + ¼ h² k_s`; read at the Runge-Kutta stages,
/// that is `k_s h² |A| / 6` more spring force, 0.43 N, so the rest is up to that force over the springs, 1.5 µm, high.
/// Also the free motion's curvature over a substep, `h² k_s |A| / M`, which bounds the rate the block keeps, still.
fn rest(w: &World) -> (f64, f64, f64) {
    let (g, h) = (-w.settings().gravity.y, w.settings().step.value());
    let want = -M * g / (K_R + K_S);
    let inertia = M + h * C + 0.25 * h * h * K_S;
    let fall = (M * g + K_S * want) / inertia;
    (want, K_S * h * h * fall / 6.0 / (K_R + K_S), h * h * K_S * fall / inertia)
}

/// The block stands on a compliant row of `k_r` = 266 kN/m (a tyre's vertical spring), set once. Kept awake, it settles
/// where the two springs share its weight, `m g / (k_r + k_s)` = 0.854 mm down, within the free motion's error
/// (`rest`), and stays there: from 5 s to 10 s it moves less than 1e-12 m, the row's position follows its travel to
/// 1e-9 and its force is `k_r` times it.
///
/// Two faults put it wrong. The row's travel through the free motion was read by the trapezoid rule on the block's
/// velocities at the substep's start and the free motion's end, though the damped joint's free motion curves: 2.1 µm a
/// substep short of where the block went, though it stood still, so the row drifted 3.7 mm from the block in 10 s.
/// The slider's damper was read at each Runge-Kutta stage's rate besides its armature `h c`, so that it weighed the
/// block's fall as `m + 3/2 h c` against the `m + h c` the row's impulses met: the block rested 9 % high, moving at
/// 0.5 mm/s in a still position.
#[test]
fn a_spring_row_on_a_damped_sprung_slider_settles_under_its_weight() {
    let tyre = ExternalKind::Compliant { stiffness: K_R, damping: 0.0, position: 0.0, least: 0.0, most: f64::INFINITY };
    let (mut w, block, start, joint, row) = hung(tyre);
    run(&mut w, block, 1200);
    let halfway = w.pose(block).unwrap().position.y;
    run(&mut w, block, 1200);
    let travel = w.pose(block).unwrap().position.y - start.y;
    assert!((travel + start.y - halfway).abs() < 1e-12, "moved {} from 5 s to 10 s", travel + start.y - halfway);
    let (want, high, curvature) = rest(&w);
    assert!(travel > want && travel - want < high, "{travel} against {want}, up to {high} high");
    let position = w.external_row_position(row).unwrap();
    assert!((position - travel).abs() < 1e-9, "the row reads {position}, the block moved {travel}");
    assert!((w.external_row_force(row).unwrap() + K_R * travel).abs() < 1e-6, "{:?}", w.external_row_force(row));
    let Some(JointMotion::Sliding { rate, .. }) = w.joint_motion(joint) else { panic!("not a slider") };
    assert!(rate.value().abs() < curvature, "still, but moving at {rate:?}, over {curvature}");
}

/// The block stands instead on a series row's carcass of `k_r`, its tread stuck (a parked tyre's grip, `series.rs`):
/// kept awake, it settles as on the spring row, within the free motion's error, its carcass deflected by its travel
/// (to 0.1 µm, which the first substeps' settling leaves between the carcass and the block: the carcass reads the
/// row's rates and the block moves by the free motion's travel) and its force `k_r` times its deflection, and from 5 s
/// to 10 s it moves less than 1e-9 m.
///
/// The carcass followed the row's rates alone, and the free motion's curvature moved the block without a rate, so the
/// carcass never saw it: the block crept down through its stuck tread, 64 µm from 5 s to 10 s (the parked car of
/// `kn-couple-traction`'s VH-05 crept uphill so, 0.17 mm a minute on 20°).
#[test]
fn a_series_row_on_a_damped_sprung_slider_holds_without_creep() {
    let tyre = ExternalKind::Series { stiffness: K_R, damping: 0.0, deflection: 0.0, tread: 0.0, drift: 0.0, cap: 1e9 };
    let (mut w, block, start, _, row) = hung(tyre);
    run(&mut w, block, 1200);
    let halfway = w.pose(block).unwrap().position.y;
    run(&mut w, block, 1200);
    let travel = w.pose(block).unwrap().position.y - start.y;
    assert!((travel + start.y - halfway).abs() < 1e-9, "crept {} from 5 s to 10 s", travel + start.y - halfway);
    let (want, high, _) = rest(&w);
    assert!(travel > want && travel - want < high, "{travel} against {want}, up to {high} high");
    let bend = w.external_row_position(row).unwrap();
    assert!((bend - travel).abs() < 1e-7, "the carcass bent {bend}, the block moved {travel}");
    assert!((w.external_row_force(row).unwrap() + K_R * bend).abs() < 1e-6, "{:?}", w.external_row_force(row));
}
