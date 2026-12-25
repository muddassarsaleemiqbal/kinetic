//! External rows (`world/external.rs`, `kn-constraint`'s `external.rs`): a clutch, a freewheel, a viscous coupling, a
//! spring, a crush zone and a lash, each against its hand calculation. Two equal steel rotors hinged about x on
//! posts of their own, in no gravity, carry the rows on the joints; a free cube carries them on a body.

use kn_math::DVec3;
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters};

use crate::{
    BodyDesc, BodyId, Drive, ExternalKind, JointError, JointId, JointKind, JointMotion, Material, Pose, RowSide,
    Settings, Shape, World,
};

/// A world with no gravity and some equal 0.2 m steel cubes, each hinged about x through its centre to a post of its
/// own, turning at `spins`: the world, the joints and each cube's moment of inertia about x.
fn rotors<const N: usize>(spins: [f64; N]) -> (World, [JointId; N], f64) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let inertia = crate::MassProperties::of(&shape, &Material::STEEL).inertia[0].value();
    let mut joints = [JointId(0, 0); N];
    for (k, (slot, spin)) in joints.iter_mut().zip(spins).enumerate() {
        let at = DVec3::new(0.0, 2.0, 2.0 * f64::from(u8::try_from(k).unwrap()));
        let post = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at - DVec3::X * 0.4));
        let post = w.add_body(&post).unwrap();
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at));
        desc.angular_velocity = DVec3::X * spin;
        let body = w.add_body(&desc).unwrap();
        let d = super::joint_here(&w, JointKind::Hinge { limits: None }, post, body, at, DVec3::X);
        *slot = w.add_joint(post, body, &d).unwrap();
    }
    (w, joints, inertia)
}

/// A hinge's rate.
fn rate(w: &World, j: JointId) -> f64 {
    let Some(JointMotion::Turning { rate, .. }) = w.joint_motion(j) else { panic!("not a hinge") };
    rate.value()
}

/// The first joint's rate less the second's, as a row's sides.
fn relative([a, b]: [JointId; 2]) -> [RowSide; 2] {
    [RowSide::Joint { joint: a, j: DVec3::X }, RowSide::Joint { joint: b, j: -DVec3::X }]
}

/// A dry clutch of `T` = 20 N·m between a rotor at 10 rad/s and one at rest slips at its cap, taking `T h / I` a step
/// off the first and putting it on the second, its torque `−T` on the first's rate less the second's; once they meet
/// at 5 rad/s (momentum kept) it sticks and carries nothing. To 1e-9.
#[test]
fn a_clutch_slips_at_its_cap_and_then_sticks() {
    let (mut w, joints, i) = rotors([10.0, 0.0]);
    let cap = 20.0;
    let row = w.add_external_row(&relative(joints), ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }).unwrap();
    let h = w.settings().step.value();
    let lock = 10.0 / (2.0 * cap / i);
    for k in 1..=240 {
        w.step();
        let t = f64::from(k) * h;
        let (a, b) = (rate(&w, joints[0]), rate(&w, joints[1]));
        if t < lock {
            assert!((a - (10.0 - cap * t / i)).abs() < 1e-9, "step {k}: {a}");
            assert!((b - cap * t / i).abs() < 1e-9, "step {k}: {b}");
            assert!((w.external_row_force(row).unwrap() + cap).abs() < 1e-9);
        } else if t > lock + h {
            assert!((a - 5.0).abs() < 1e-9 && (b - 5.0).abs() < 1e-9, "step {k}: {a}, {b}");
            assert!(w.external_row_force(row).unwrap().abs() < 1e-9);
        }
    }
    assert!(lock < 0.5, "the clutch should have locked within the run: {lock} s");
}

/// A freewheel (`J v ≥ 0` on the second rotor's rate less the first's): the first at 5 rad/s takes the second with it,
/// both at 2.5 rad/s at once; driven forward, the second overruns and the first keeps its 2.5 rad/s; driven back by
/// `τ`, the second slows onto the first and then takes it along, both together at `(L₀ − τ t) / 2I`. To 1e-9.
#[test]
fn a_freewheel_drives_one_way_and_overruns_the_other() {
    let (mut w, joints, i) = rotors([5.0, 0.0]);
    let [a, b] = joints;
    w.add_external_row(&relative([b, a]), ExternalKind::OneWay { rate: 0.0 }).unwrap();
    w.step();
    assert!((rate(&w, a) - 2.5).abs() < 1e-9 && (rate(&w, b) - 2.5).abs() < 1e-9);
    let h = w.settings().step.value();
    let tau = 10.0;
    let drive = |torque: f64| Drive::Torque {
        torque: NewtonMeters::new(torque),
        damping: NewtonMeterSecondsPerRadian::new(0.0),
    };
    w.set_joint_drive(b, drive(tau));
    for k in 1..=120 {
        w.step();
        assert!((rate(&w, a) - 2.5).abs() < 1e-9, "step {k}: the driver moved, {}", rate(&w, a));
        let want = 2.5 + tau * f64::from(k) * h / i;
        assert!((rate(&w, b) - want).abs() < 1e-9, "step {k}: {} against {want}", rate(&w, b));
    }
    let momentum = i * (rate(&w, a) + rate(&w, b));
    w.set_joint_drive(b, drive(-tau));
    for _ in 0..1200 {
        w.step();
    }
    let together = (momentum - tau * 1200.0 * h) / (2.0 * i);
    assert!((rate(&w, a) - together).abs() < 1e-9, "{} against {together}", rate(&w, a));
    assert!((rate(&w, b) - together).abs() < 1e-9, "{} against {together}", rate(&w, b));
}

/// A viscous coupling of `c` between the rotors (a compliant row of no stiffness) takes their difference down by
/// `1 / (1 + 2 h c / I)` a step, backward Euler's, keeping their momentum, its torque `−c` times the difference left.
/// With `2 h c / I` = 50, as stiff as a fluid coupling at a high slip, it never overshoots. To 1e-9.
#[test]
fn a_viscous_coupling_damps_the_rotors_together() {
    let (mut w, joints, i) = rotors([8.0, -2.0]);
    let h = w.settings().step.value();
    let c = 25.0 * i / h;
    let kind = ExternalKind::Compliant {
        stiffness: 0.0,
        damping: c,
        position: 0.0,
        least: f64::NEG_INFINITY,
        most: f64::INFINITY,
    };
    let row = w.add_external_row(&relative(joints), kind).unwrap();
    let mut gap = 10.0;
    for k in 0..5 {
        w.step();
        gap /= 1.0 + 2.0 * h * c / i;
        let (a, b) = (rate(&w, joints[0]), rate(&w, joints[1]));
        assert!((a - b - gap).abs() < 1e-9 * 10.0, "step {k}: {} against {gap}", a - b);
        assert!((a + b - 6.0).abs() < 1e-9, "step {k}: momentum {}", a + b);
        let torque = w.external_row_force(row).unwrap();
        assert!((torque + c * gap).abs() < 1e-9 * c * 10.0, "step {k}: {torque} against {}", -c * gap);
    }
}

/// A free 0.2 m steel cube (62.8 kg) under gravity, on a spring of `k` = 1 MN/m and a critical damper along y through
/// its centre (a compliant row on the body), settles where the spring takes its weight, `m g / k` = 0.616 mm down,
/// the row's position following the cube's own travel and its force `m g`. After 2 s (250 time constants `√(m/k)`),
/// to 1e-9: still, it sleeps there. (With 10 kN/m it fell asleep still settling, 14 µm short, its speed under the
/// sleep speed for half a second: the sleep test, not the spring's.)
#[test]
fn a_spring_on_a_body_settles_under_its_weight() {
    let mut w = World::new(Settings::default());
    let g = -w.settings().gravity.y;
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let m = crate::MassProperties::of(&shape, &Material::STEEL).mass.value();
    let start = DVec3::Y * 5.0;
    let cube = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start))).unwrap();
    let k = 1e6;
    let kind = ExternalKind::Compliant {
        stiffness: k,
        damping: 2.0 * (k * m).sqrt(),
        position: 0.0,
        least: f64::NEG_INFINITY,
        most: f64::INFINITY,
    };
    let side = RowSide::Body { body: cube, force: DVec3::Y, point: start, moment: DVec3::ZERO };
    let row = w.add_external_row(&[side], kind).unwrap();
    for _ in 0..480 {
        w.step();
    }
    let travel = w.pose(cube).unwrap().position.y - start.y;
    let want = -m * g / k;
    assert!((travel - want).abs() < 1e-9, "{travel} against {want}");
    let position = w.external_row_position(row).unwrap();
    assert!((position - travel).abs() < 1e-9, "the row reads {position}, the cube moved {travel}");
    assert!((w.external_row_force(row).unwrap() - m * g).abs() < 1e-6, "{:?}", w.external_row_force(row));
}

/// A free cube at 2 m/s into a crush zone of `F` = `4 m` N (a crush row on its centre, touching at once) slows by
/// `F h / m` a step and stops after 0.5 m, pushed back by nothing, while the stroke is 1 m; with a 0.2 m stroke it
/// slows the same way until the zone bottoms out at 0.2 m, where it stops dead. To 1e-9.
#[test]
fn a_crush_zone_folds_at_its_force_and_bottoms_out() {
    for stroke in [1.0, 0.2] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let shape = Shape::cuboid(DVec3::splat(0.2));
        let m = crate::MassProperties::of(&shape, &Material::STEEL).mass.value();
        let start = DVec3::Y * 5.0;
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start));
        desc.velocity = DVec3::Y * -2.0;
        let cube = w.add_body(&desc).unwrap();
        let side = RowSide::Body { body: cube, force: DVec3::Y, point: start, moment: DVec3::ZERO };
        let row = w.add_external_row(&[side], ExternalKind::Crush { gap: 0.0, cap: 4.0 * m, stroke }).unwrap();
        let h = w.settings().step.value();
        let mut was = start.y;
        for k in 1..=480 {
            w.step();
            let v = w.velocity(cube).unwrap().0.y;
            let y = w.pose(cube).unwrap().position.y;
            let slowing = (-2.0 + 4.0 * f64::from(k) * h).min(0.0);
            if start.y - y < stroke - 2.0 * h {
                assert!((v - slowing).abs() < 1e-9, "stroke {stroke}, step {k}: {v} against {slowing}");
            }
            assert!(y <= was + 1e-12, "stroke {stroke}, step {k}: pushed back up");
            was = y;
        }
        let travel = start.y - was;
        let want = if stroke > 0.5 { 0.5 } else { stroke };
        let (v, position) = (w.velocity(cube).unwrap().0.y, w.external_row_position(row).unwrap());
        assert!(v.abs() < 1e-9, "stroke {stroke}: still moving at {v}");
        assert!((travel - want).abs() < 1e-2, "stroke {stroke}: {travel} against {want}");
        assert!((position + travel).abs() < 1e-9, "stroke {stroke}: the row reads {position}");
        if stroke < 0.5 {
            assert!((travel - stroke).abs() < 1e-9, "the zone bottomed out at {travel}");
        }
    }
}

/// A lash of ±0.1 rad between the rotors (the first at 1 rad/s, the second at rest, the play centred): the first
/// turns freely until it has taken up the 0.1 rad, the second untouched, then strikes the stop and the two go on
/// together at 0.5 rad/s, momentum kept; the lower stop took the blow, the upper none. To 1e-9.
#[test]
fn a_lash_lets_the_rotors_move_freely_then_takes_them_together() {
    let (mut w, joints, _) = rotors([0.0, 1.0]);
    let [lower, upper] = w.add_lash(&relative(joints), 0.1, 0.0).unwrap();
    let h = w.settings().step.value();
    let mut struck = false;
    for k in 1..=72 {
        w.step();
        let (a, b) = (rate(&w, joints[0]), rate(&w, joints[1]));
        if f64::from(k) * h < 0.1 - h {
            assert!(a.abs() < 1e-12 && (b - 1.0).abs() < 1e-12, "step {k}: {a}, {b}");
        }
        struck |= w.external_row_force(lower).unwrap() > 0.0;
        assert!(w.external_row_force(upper).unwrap().abs() < 1e-12, "step {k}: the upper stop pushed");
    }
    assert!(struck, "the lower stop never pushed");
    let (a, b) = (rate(&w, joints[0]), rate(&w, joints[1]));
    assert!((a - 0.5).abs() < 1e-9 && (b - 0.5).abs() < 1e-9, "{a}, {b}");
    let x = w.external_row_position(lower).unwrap();
    assert!(x.abs() < 1e-6, "the lower stop's gap {x}");
}

/// Rows that cannot be solved are refused: no side that moves, a joint that is not a tree joint, a body not in the
/// world, a compliant row that is neither spring nor damper or whose bounds cross, a negative stroke. A removed row
/// carries nothing and cannot be set again.
#[test]
fn bad_external_rows_are_refused_and_removed_rows_act_no_more() {
    let (mut w, joints, _) = rotors([1.0, 0.0]);
    let post = BodyId(0, 0);
    let still = RowSide::Body { body: post, force: DVec3::Y, point: DVec3::ZERO, moment: DVec3::ZERO };
    let one_way = ExternalKind::OneWay { rate: 0.0 };
    assert_eq!(w.add_external_row(&[still], one_way), Err(JointError::BothStatic));
    let nobody = RowSide::Body { body: BodyId(99, 0), force: DVec3::Y, point: DVec3::ZERO, moment: DVec3::ZERO };
    assert_eq!(w.add_external_row(&[nobody], one_way), Err(JointError::NoSuchBody));
    let sides = relative(joints);
    let limp = ExternalKind::Compliant { stiffness: 0.0, damping: 0.0, position: 0.0, least: 0.0, most: 1.0 };
    assert_eq!(w.add_external_row(&sides, limp), Err(JointError::BadExternalRow));
    let crossed = ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 1.0, most: 0.0 };
    assert_eq!(w.add_external_row(&sides, crossed), Err(JointError::BadExternalRow));
    let deep = ExternalKind::Crush { gap: 0.0, cap: 1.0, stroke: -1.0 };
    assert_eq!(w.add_external_row(&sides, deep), Err(JointError::BadExternalRow));
    assert_eq!(w.add_external_row(&[], one_way), Err(JointError::BadExternalRow));
    let row = w.add_external_row(&relative([joints[1], joints[0]]), one_way).unwrap();
    assert!(w.remove_external_row(row));
    assert!(!w.remove_external_row(row));
    let refused = w.refused();
    assert!(!w.set_external_row(row, one_way));
    assert_eq!(w.refused(), refused + 1);
    for _ in 0..10 {
        w.step();
    }
    assert!((rate(&w, joints[0]) - 1.0).abs() < 1e-12 && rate(&w, joints[1]).abs() < 1e-12);
}

/// A free 0.2 m steel cube under gravity on a resisting row along y (a tool against a bank): with a cap of twice its
/// weight it is held still, the row carrying `m g`; with half its weight it yields, falling at `g / 2` with the row at
/// its cap; thrown up at 1 m/s it is never pulled back, slowing at `g` alone. To 1e-9.
#[test]
fn a_resisting_row_holds_up_to_its_cap_and_never_pulls() {
    for (cap_weights, up) in [(2.0, 0.0), (0.5, 0.0), (2.0, 1.0)] {
        let mut w = World::new(Settings::default());
        let g = -w.settings().gravity.y;
        let h = w.settings().step.value();
        let shape = Shape::cuboid(DVec3::splat(0.2));
        let m = crate::MassProperties::of(&shape, &Material::STEEL).mass.value();
        let start = DVec3::Y * 5.0;
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start));
        desc.velocity = DVec3::Y * up;
        let cube = w.add_body(&desc).unwrap();
        let side = RowSide::Body { body: cube, force: DVec3::Y, point: start, moment: DVec3::ZERO };
        let cap = cap_weights * m * g;
        let row = w.add_external_row(&[side], ExternalKind::Resist { cap, rate: 0.0 }).unwrap();
        for k in 1..=24 {
            w.step();
            let v = w.velocity(cube).unwrap().0.y;
            let t = f64::from(k) * h;
            let (want, force) = if up > 0.0 {
                (up - g * t, 0.0)
            } else if cap_weights >= 1.0 {
                (0.0, m * g)
            } else {
                (-(g - cap / m) * t, cap)
            };
            if up > 0.0 && want < 0.0 {
                break;
            }
            assert!((v - want).abs() < 1e-9, "cap {cap_weights}, up {up}, step {k}: {v} against {want}");
            let got = w.external_row_force(row).unwrap();
            assert!((got - force).abs() < 1e-6, "cap {cap_weights}, up {up}, step {k}: {got} against {force}");
        }
    }
}

/// A resisting row moved onto a new direction (`set_external_row_sides`) resists along it from the next step: a cube
/// in no gravity sliding at 1 m/s along +x and +z each is stopped along x alone by a row along −x of cap far above what
/// it takes, and then along z alone once the row is turned to −z. The row will not move onto another body.
#[test]
fn a_resisting_row_follows_its_new_sides() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let start = DVec3::Y * 2.0;
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start));
    desc.velocity = DVec3::new(1.0, 0.0, 1.0);
    let cube = w.add_body(&desc).unwrap();
    let other = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start + DVec3::Y * 3.0))).unwrap();
    let side = |body: BodyId, force: DVec3, point: DVec3| RowSide::Body { body, force, point, moment: DVec3::ZERO };
    let row =
        w.add_external_row(&[side(cube, -DVec3::X, start)], ExternalKind::Resist { cap: 1e9, rate: 0.0 }).unwrap();
    w.step();
    let v = w.velocity(cube).unwrap().0;
    assert!(v.x.abs() < 1e-9 && (v.z - 1.0).abs() < 1e-9, "{v}");
    let here = w.pose(cube).unwrap().position;
    assert!(w.set_external_row_sides(row, &[side(cube, -DVec3::Z, here)]));
    w.step();
    let v = w.velocity(cube).unwrap().0;
    assert!(v.length() < 1e-9, "{v}");
    let refused = w.refused();
    assert!(!w.set_external_row_sides(row, &[side(other, -DVec3::Z, here)]));
    assert_eq!(w.refused(), refused + 1);
}

/// A drive holding a speed and a resisting row along the same line against it (a cylinder pushing a tool into the
/// bank): the two rows depend on each other, and the solve must put the weaker at its cap. A 0.5 m steel cube held
/// level by a guide, driven along +x at 0.6 m/s by a row capped at `drive`, against a resisting row capped at `bank`:
/// where the drive is the stronger the cube keeps its speed and both rows carry the bank's cap (and a cube at rest
/// is brought to the drive's speed in one step, then held there); where the bank is, a cube at rest stays at rest and
/// both carry the drive's. Before the solve put unmet dependent rows at a bound, it
/// dropped the resisting row and the cube went on at 0.6 m/s through a bank that carried nothing.
#[test]
fn a_drive_against_a_resisting_row_meets_the_weaker_cap() {
    for (drive, bank, from, speed) in [(1e6, 5000.0, 0.6, 0.6), (1e6, 5000.0, 0.0, 0.6), (5000.0, 1e6, 0.0, 0.0)] {
        let mut w = World::new(Settings::default());
        let start = DVec3::Y * 2.0;
        let mut desc = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.5)), Material::STEEL, Pose::at(start));
        desc.velocity = DVec3::X * from;
        let b = w.add_body(&desc).unwrap();
        let along = |force: DVec3| [RowSide::Body { body: b, force, point: start, moment: DVec3::ZERO }];
        let push =
            w.add_external_row(&along(DVec3::X), ExternalKind::Bounded { cap: drive, slope: 0.0, rate: 0.6 }).unwrap();
        w.add_external_row(&along(DVec3::Y), ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate: 0.0 }).unwrap();
        let held = w.add_external_row(&along(-DVec3::X), ExternalKind::Resist { cap: bank, rate: 0.0 }).unwrap();
        let weaker = drive.min(bank);
        for k in 0..24 {
            w.step();
            let v = w.velocity(b).unwrap().0.x;
            assert!((v - speed).abs() < 1e-9, "drive {drive}, bank {bank}, step {k}: {v}");
            for (row, name) in [(push, "drive"), (held, "bank")].into_iter().filter(|_| k > 0 || from == speed) {
                let f = w.external_row_force(row).unwrap();
                assert!(
                    (f - weaker).abs() < 1e-6 * weaker,
                    "drive {drive}, bank {bank}, step {k}: the {name} gave {f}"
                );
            }
        }
    }
}

/// A free cube pushed into a crush zone by a steady force `P` above its crushing force `F` moves as the difference
/// drives it, `y = −(P − F) t² / 2m`, whatever the two forces' size: within the stroke the zone holds back only `F`,
/// at every step. Pushed 1 % over, and 10 % over, a zone of 10, 1,000 and 100,000 times the cube's weight, its stroke
/// far past the travel. To 1e-6. (The zone gave its whole impulse to the biased pass that moves the positions: the
/// velocity came out right and the travel short, the cube standing still at a thousand weights.)
#[test]
fn a_crush_zone_pushed_past_its_force_gives_way_by_the_difference() {
    for weights in [10.0, 1e3, 1e5] {
        for over in [0.01, 0.1] {
            let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
            let shape = Shape::cuboid(DVec3::splat(0.2));
            let m = crate::MassProperties::of(&shape, &Material::STEEL).mass.value();
            let start = DVec3::Y * 5.0;
            let cube = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start))).unwrap();
            let side = RowSide::Body { body: cube, force: DVec3::Y, point: start, moment: DVec3::ZERO };
            let cap = weights * m * 9.81;
            let _ = w.add_external_row(&[side], ExternalKind::Crush { gap: 0.0, cap, stroke: 1e9 }).unwrap();
            let push = cap * (1.0 + over);
            let steps = 120;
            for _ in 0..steps {
                let at = w.pose(cube).unwrap().position;
                w.apply_force(cube, DVec3::Y * -push, at);
                w.step();
            }
            let t = f64::from(steps) * w.settings().step.value();
            let want = 0.5 * (push - cap) / m * t * t;
            let travel = start.y - w.pose(cube).unwrap().position.y;
            let v = -w.velocity(cube).unwrap().0.y;
            assert!((v - (push - cap) / m * t).abs() < 1e-6 * v, "{weights} weights, {over} over: v {v}");
            assert!((travel - want).abs() < 1e-6 * want, "{weights} weights, {over} over: {travel} against {want}");
        }
    }
}

/// A drive pushing a cube down with no more than `F` into a crush zone that folds only at 1.5 `F` (gravity off) does
/// not crush it: the zone holds and the cube stands still, the zone carrying the drive's `F`. To 1e-9. Given half its
/// force in the biased pass while the drive gave all of its own there, the zone moved the positions as if it held only
/// half, and folded under any drive past half its force.
#[test]
fn a_crush_zone_holds_a_drive_under_its_force() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let start = DVec3::Y * 5.0;
    let cube = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(start))).unwrap();
    let side = RowSide::Body { body: cube, force: DVec3::Y, point: start, moment: DVec3::ZERO };
    let f = 1000.0;
    let crush = w.add_external_row(&[side], ExternalKind::Crush { gap: 0.0, cap: 1.5 * f, stroke: 1.0 }).unwrap();
    let _drive = w.add_external_row(&[side], ExternalKind::Bounded { cap: f, slope: 0.0, rate: -0.05 }).unwrap();
    for _ in 0..240 {
        w.step();
    }
    let moved = start.y - w.pose(cube).unwrap().position.y;
    assert!(moved.abs() < 1e-9, "the zone folded by {moved} m");
    let load = w.external_row_force(crush).unwrap();
    assert!((load - f).abs() < 1e-6, "the zone carried {load} N");
}

/// A cube held up by a rigid row through a point 0.3 m from its centre, a second row holding it level: the first pushes
/// it with its whole weight, up, where it is held; the second pushes nothing.
#[test]
fn a_held_cubes_push_is_its_weight_where_it_is_held() {
    let mut w = World::new(Settings::default());
    let cube = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::Y));
    let body = w.add_body(&cube).unwrap();
    let point = DVec3::new(0.3, 1.0, 0.0);
    let hold = ExternalKind::Bounded { cap: 1e6, slope: 0.0, rate: 0.0 };
    let side = |force: DVec3, moment: DVec3| [RowSide::Body { body, force, point, moment }];
    w.add_external_row(&side(DVec3::Y, DVec3::ZERO), hold).unwrap();
    w.add_external_row(&side(DVec3::ZERO, DVec3::Z), hold).unwrap();
    (0..60).for_each(|_| w.step());
    let pushes: Vec<_> = w.row_pushes().collect();
    let weight = 0.008 * Material::STEEL.density.value() * w.settings().gravity.length();
    assert_eq!(pushes.len(), 1, "{pushes:?}");
    assert!(pushes[0].body == body && (pushes[0].point - point).length() < 1e-6, "{pushes:?}");
    assert!((pushes[0].force - DVec3::Y * weight).length() < 1e-6 * weight, "{pushes:?} against {weight}");
}

/// Two rotors at 5 rad/s, each driven through a compliant coupling as a hydraulic motor drives its shaft (`T − d (ω − 5)`)
/// against a row that takes `T` at 5 rad/s: a brake at its cap, a viscous drag, a tread sliding at its cap. Each stays at
/// 5 rad/s and turns by just that a step, so the shaft moves the oil its rate says. Before the rows gave trees that move
/// by their end rates their whole impulse in the biased pass, each turned at 5.077 rad/s with these numbers, `½ T h / I`
/// over `1 + d h / I` faster than it read. To 1e-9.
#[test]
fn a_shaft_driven_by_oil_against_a_load_turns_at_the_rate_it_reads() {
    let (.., i) = rotors([5.0; 2]);
    let h = Settings::default().step.value();
    let (torque, d) = (0.2 * i / h, 0.3 * i / h);
    let loads = [
        ExternalKind::Bounded { cap: torque, slope: 0.0, rate: 0.0 },
        ExternalKind::Compliant {
            stiffness: 0.0,
            damping: torque / 5.0,
            position: 0.0,
            least: f64::NEG_INFINITY,
            most: f64::INFINITY,
        },
        ExternalKind::Series {
            stiffness: 1e3 * torque,
            damping: 0.0,
            deflection: 0.0,
            tread: 1.0 / torque,
            drift: 0.0,
            cap: torque,
        },
    ];
    for load in loads {
        let (mut w, joints, _) = rotors([5.0; 2]);
        for joint in joints {
            w.add_external_row(&[RowSide::Joint { joint, j: DVec3::X }], load).unwrap();
        }
        let oil = w.add_compliant_coupling(&joints).unwrap();
        let rows = [vec![(0, 1.0)], vec![(1, 1.0)]];
        w.set_compliant_coupling(oil, &rows, &[1.0 / d, 0.0, 0.0, 1.0 / d], &[5.0 + torque / d; 2]);
        let angle = |w: &World| match w.joint_motion(joints[0]) {
            Some(JointMotion::Turning { angle, .. }) => angle.value(),
            _ => panic!("not a hinge"),
        };
        for _ in 0..200 {
            w.step();
        }
        let before = angle(&w);
        w.step();
        let (reads, turned) = (rate(&w, joints[0]), (angle(&w) - before) / h);
        assert!((reads - 5.0).abs() < 1e-9 && (turned - 5.0).abs() < 1e-9, "{load:?}: reads {reads}, turns {turned}");
    }
}

/// An epicyclic gear's three shafts, `u₀ + 2 u₁ − 3 u₂ = 0`, the second standing while the other two turn: it is one machine with
/// them, so it does not fall asleep, and a torque `T` on the third's shaft alone moves it at once as the gear asks, by
/// `6 T t / (14 I)`. A row on three trees joined none of them, and a sleeping shaft held the gear as if it were locked.
#[test]
fn a_shaft_that_stands_in_a_turning_epicyclic_gear_stays_awake() {
    let (mut w, joints, i) = rotors([3.0, 0.0, 1.0]);
    let side = |k: usize, j: f64| RowSide::Joint { joint: joints[k], j: DVec3::X * j };
    let row = [side(0, 1.0), side(1, 2.0), side(2, -3.0)];
    let holds = ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate: 0.0 };
    w.add_external_row(&row, holds).unwrap();
    for _ in 0..960 {
        w.step();
    }
    assert!(rate(&w, joints[1]).abs() < 1e-9 && (rate(&w, joints[0]) - 3.0).abs() < 1e-9);
    let (torque, h) = (0.5, w.settings().step.value());
    let on = Drive::Torque { torque: NewtonMeters::new(torque), damping: NewtonMeterSecondsPerRadian::new(0.0) };
    w.set_joint_drive(joints[2], on);
    for _ in 0..24 {
        w.step();
    }
    let asked = 6.0 * torque * 24.0 * h / (14.0 * i);
    let went = rate(&w, joints[1]);
    assert!((went - asked).abs() < 1e-6 * asked, "it turns at {went} rad/s where the gear asks {asked}");
}
