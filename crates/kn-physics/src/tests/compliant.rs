//! Compliant couplings (`world/compliant.rs`): rows on joints' rates with a compliance, solved in every substep.

use kn_math::DVec3;
use kn_units::KilogramsPerCubicMeter;

use crate::{BodyDesc, JointId, JointKind, JointMotion, Material, Pose, Settings, Shape, World};

/// Two frictionless carriages in no gravity, each sliding along x on a post of its own: A of 1 kg at 2 m/s, B of 4 kg
/// at rest, one compliant row on their rates, `q̇_A − q̇_B`, of admittance `y` and target 0: a damper of `1 / y`
/// between them. Returns the world and the two sliders.
fn carriages(substeps: usize) -> (World, [JointId; 2]) {
    let settings = Settings { gravity: DVec3::ZERO, substeps, ..Settings::default() };
    let mut w = World::new(settings);
    let ice = |kg: f64| Material { density: KilogramsPerCubicMeter::new(kg / 1e-3), friction: 0.0, ..Material::STEEL };
    let cube = Shape::cuboid(DVec3::splat(0.1));
    let mut joints = Vec::new();
    for (z, kg, v) in [(0.0, 1.0, 2.0), (2.0, 4.0, 0.0)] {
        let post = w.add_body(&BodyDesc::fixed(cube, Material::STEEL, Pose::at(DVec3::new(0.0, 2.0, z)))).unwrap();
        let mut d = BodyDesc::dynamic(cube, ice(kg), Pose::at(DVec3::new(0.0, 2.0, z + 0.5)));
        d.velocity = DVec3::X * v;
        let cart = w.add_body(&d).unwrap();
        w.set_group(post, 1);
        w.set_group(cart, 1);
        let at = DVec3::new(0.0, 2.0, z + 0.25);
        let desc = super::joint_here(&w, JointKind::Slider { limits: None }, post, cart, at, DVec3::X);
        joints.push(w.add_joint(post, cart, &desc).unwrap());
    }
    let [a, b] = [joints[0], joints[1]];
    (w, [a, b])
}

fn slide(w: &World, j: JointId) -> (f64, f64) {
    match w.joint_motion(j) {
        Some(JointMotion::Sliding { travel, rate }) => (travel.value(), rate.value()),
        _ => (f64::NAN, f64::NAN),
    }
}

/// The carriages' damper, solved in each substep of `h` as the rows' implicit step: their relative rate falls by
/// `1 + h w / y` a substep (`w = 1/m_A + 1/m_B`), their momentum is kept, and each moves by its end rate, `h q̇`,
/// so the network the rows stand for sees the motion they solved for (`kn-constraint`, `substep.rs`). At one substep
/// and at four, with `h w / y` from 0.005 to 52 (a damper from soft to all but rigid). Tolerance: 1e-8 of the relative
/// rate (the joint blocks' regularisation, 1e-10 of each row's diagonal, against `y / h` as small as 1/50 of it), 1e-12
/// on the momentum and the motion (and on a relative rate damped out to rounding).
#[test]
fn a_compliant_coupling_is_the_implicit_damper_its_admittance_stands_for() {
    for substeps in [1_u32, 4] {
        for y in [1e-4, 1e-2, 1.0] {
            let (mut w, [a, b]) = carriages(usize::try_from(substeps).unwrap());
            let c = w.add_compliant_coupling(&[a, b]).unwrap();
            let h = w.settings().step.value() / f64::from(substeps);
            let fall = 1.0 + h * 1.25 / y;
            for n in 0..4 {
                let ((xa, va), (xb, vb)) = (slide(&w, a), slide(&w, b));
                w.set_compliant_coupling(c, &[vec![(0, 1.0), (1, -1.0)]], &[y], &[0.0]);
                w.step();
                let ((xa1, va1), (xb1, vb1)) = (slide(&w, a), slide(&w, b));
                let expected = (va - vb) / fall.powi(i32::try_from(substeps).unwrap());
                let tol = 1e-8 * (va - vb).abs() + 1e-12;
                assert!(((va1 - vb1) - expected).abs() <= tol, "{substeps} substeps, y {y}, step {n}: {va1} − {vb1}");
                let momentum = va + 4.0 * vb;
                assert!((va1 + 4.0 * vb1 - momentum).abs() <= 1e-12 * momentum, "momentum, step {n}: {va1}, {vb1}");
                if substeps == 1 {
                    assert!((xa1 - xa - h * va1).abs() <= 1e-12, "A moved {} at {va1} m/s", xa1 - xa);
                    assert!((xb1 - xb - h * vb1).abs() <= 1e-12, "B moved {} at {vb1} m/s", xb1 - xb);
                }
            }
            assert!(w.compliant_coupling(c).is_some_and(|k| k.lambda.len() == 1), "its impulse is kept");
        }
    }
}

/// A compliant coupling given rows it cannot take (an admittance not symmetric, a diagonal not positive, a row on a
/// joint it does not have, a size that does not match) is left slack and counted: the carriages keep their rates.
#[test]
fn a_compliant_coupling_refuses_rows_it_cannot_take() {
    let (mut w, [a, b]) = carriages(1);
    let c = w.add_compliant_coupling(&[a, b]).unwrap();
    let row = vec![(0, 1.0), (1, -1.0)];
    type Case = (Vec<Vec<(usize, f64)>>, Vec<f64>, Vec<f64>);
    let bad: [Case; 4] = [
        (vec![row.clone(), vec![(0, 1.0)]], vec![1.0, 0.5, 0.4, 1.0], vec![0.0, 0.0]),
        (vec![row.clone()], vec![-1.0], vec![0.0]),
        (vec![vec![(0, 1.0), (2, -1.0)]], vec![1.0], vec![0.0]),
        (vec![row], vec![1.0, 0.0], vec![0.0]),
    ];
    for (i, (rows, admittance, targets)) in bad.iter().enumerate() {
        let before = w.refused();
        w.set_compliant_coupling(c, rows, admittance, targets);
        assert_eq!(w.refused(), before + 1, "case {i} counted");
        w.step();
        let ((_, va), (_, vb)) = (slide(&w, a), slide(&w, b));
        assert!((va - 2.0).abs() < 1e-12 && vb.abs() < 1e-12, "case {i}: slack, A at {va}, B at {vb}");
    }
    assert!(w.add_compliant_coupling(&[a]).is_err(), "one joint couples nothing");
    assert!(w.add_compliant_coupling(&[a, a]).is_err(), "a joint named twice");
}

/// A loop joint closing on a carriage's tree (a ball joint from A's post to B) keeps a
/// compliant coupling off it: added, it is refused; added before the loop, it is left slack once the loop closes, and
/// not counted as a refusal of its rows. Such a tree's ports keep their lines (`World::closes_a_loop`).
#[test]
fn a_compliant_coupling_is_refused_on_a_tree_a_loop_joint_closes_on() {
    let close = |w: &mut World, a: JointId, b: JointId| {
        let (post, _) = w.joint_bodies(a).unwrap();
        let (_, cart) = w.joint_bodies(b).unwrap();
        let at = w.pose(cart).unwrap().position;
        let desc = super::joint_here(w, JointKind::Ball, post, cart, at, DVec3::X);
        w.add_joint(post, cart, &desc).unwrap();
    };
    let (mut w, [a, b]) = carriages(1);
    close(&mut w, a, b);
    assert!(w.add_compliant_coupling(&[a, b]).is_err(), "a tree a loop joint closes on");

    let (mut w, [a, b]) = carriages(1);
    let c = w.add_compliant_coupling(&[a, b]).unwrap();
    close(&mut w, a, b);
    let before = w.refused();
    w.set_compliant_coupling(c, &[vec![(0, 1.0), (1, -1.0)]], &[1e-2], &[0.0]);
    assert_eq!(w.refused(), before, "not counted");
    assert!(w.compliant_coupling(c).is_some_and(|k| k.rows.is_empty()), "left slack");
}

/// A world with a compliant coupling, saved partway and restored, goes on as the one it was saved from, to the bit:
/// its rows, their admittance and targets, the impulses held through the next free motion and the joints marked to
/// move by their end rate are part of the save (decisions §124). Both are given the same rows each step, as a
/// network's group sets them, with a target that moves.
#[test]
fn a_world_with_a_compliant_coupling_restores_bit_for_bit() {
    let (mut w, [a, b]) = carriages(4);
    let c = w.add_compliant_coupling(&[a, b]).unwrap();
    let rows = [vec![(0, 1.0), (1, -1.0)]];
    let target = |n: i32| 0.3 * f64::from(n % 7) - 0.5;
    for n in 0..30 {
        w.set_compliant_coupling(c, &rows, &[1e-2], &[target(n)]);
        w.step();
    }
    let mut back = World::restore(&w.save().unwrap()).unwrap();
    let state = |w: &World| {
        let mut s = String::new();
        w.write_state(&mut s).unwrap();
        s
    };
    assert_eq!(state(&w), state(&back), "restored");
    for n in 30..90 {
        w.set_compliant_coupling(c, &rows, &[1e-2], &[target(n)]);
        back.set_compliant_coupling(c, &rows, &[1e-2], &[target(n)]);
        w.step();
        back.step();
        assert_eq!(state(&w), state(&back), "step {n}");
    }
    assert!(w.compliant_coupling(c).is_some_and(|k| k.lambda.iter().any(|&l| l != 0.0)), "it pushed");
}
