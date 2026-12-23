//! An external row beside a joint's own dry friction: each moves the joint as far as its force says, whatever the other does.

use kn_math::DVec3;
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Newtons};

use crate::{
    BodyDesc, ExternalKind, JointDesc, JointFriction, JointId, JointKind, JointMotion, MassProperties, Material, Pose,
    RowSide, Settings, Shape, World,
};

/// 3 kg on a level slider with 150 N of friction, thrown along it at `speed`, and what pushes on its coordinate.
fn slid(speed: f64, kind: ExternalKind) -> (World, JointId) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::splat(0.1));
    let post = w.add_body(&BodyDesc::fixed(shape, Material::STEEL, Pose::at(DVec3::Y))).unwrap();
    let mass = MassProperties {
        mass: Kilograms::new(3.0),
        inertia: [KilogramMetersSquared::new(0.01); 3],
        volume: CubicMeters::new(shape.volume().value()),
    };
    let block = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::ZERO)).with_mass(mass);
    let block = w.add_body(&BodyDesc { velocity: DVec3::Z * speed, ..block }).unwrap();
    let desc = JointDesc::new(JointKind::Slider { limits: None }, DVec3::NEG_Y, DVec3::ZERO, DVec3::Z);
    let joint = w.add_joint(post, block, &desc).unwrap();
    w.set_joint_friction(joint, JointFriction { force: Newtons::new(150.0), ..JointFriction::default() });
    w.add_external_row(&[RowSide::Joint { joint, j: DVec3::X }], kind).unwrap();
    (w, joint)
}

fn at(w: &World, joint: JointId) -> (f64, f64) {
    match w.joint_motion(joint) {
        Some(JointMotion::Sliding { travel, rate }) => (travel.value(), rate.value()),
        _ => (f64::NAN, f64::NAN),
    }
}

/// Met by a stop of 90 kN a millimetre, it leaves slower than it came. The friction took back half of what the stop had moved
/// it, and the stop, which found it further in than it had solved for, threw it out at more than it came with (decisions §864).
#[test]
fn a_stop_beside_friction_gives_nothing() {
    for speed in [0.5, 2.0, 8.0] {
        let gap = |x: f64| ExternalKind::Compliant {
            stiffness: 9e7,
            damping: 0.0,
            position: x - 0.004,
            least: f64::NEG_INFINITY,
            most: 0.0,
        };
        let (mut w, joint) = slid(speed, gap(0.0));
        let mut fastest = 0.0_f64;
        for _ in 0..240 {
            w.step();
            fastest = fastest.max(at(&w, joint).1.abs());
        }
        println!("{speed} m/s: at most {fastest:.3} m/s");
        assert!(fastest <= speed, "{speed} {fastest}");
    }
}

/// Pushed by 300 N it gains `(300 − 150) / 3` = 50 m/s² and goes as far as its speed says; by 140 N it stays.
#[test]
fn a_push_beside_friction_moves_by_what_is_left() {
    let push = |f: f64| ExternalKind::Compliant { stiffness: 0.0, damping: 1e-3, position: 0.0, least: f, most: f };
    for (f, want) in [(300.0, 50.0), (140.0, 0.0)] {
        let (mut w, joint) = slid(0.0, push(f));
        for _ in 0..24 {
            w.step();
        }
        let (x, v) = at(&w, joint);
        println!("{f} N: {x:.4} m at {v:.4} m/s");
        assert!((v - want * 0.1).abs() < 1e-6 + 1e-3 * want, "{f}: {v}");
        assert!((x - want * 0.005).abs() < 1e-9 + 5e-5 * want, "{f}: {x}");
    }
}

/// A 2.5 kg weight on a slider met by a stop as stiff as 5.3e8 N/m, 244 radians a substep, that only pushes: whichever
/// way its spring's force is read, over the substep's end or its mean, it leaves no faster than it came (decisions
/// §865). Read at its end after the solve it left at 109 m/s; averaged and solved once, with 12 kJ in its spring.
#[test]
fn a_stiff_stop_gives_a_weight_back_no_more_than_it_brought() {
    for (speed, mean) in [(9.7, false), (9.7, true), (1.0, false), (1.0, true)] {
        let mut w =
            World::new(Settings { step: kn_units::Seconds::new(1.0 / 60.0), substeps: 4, ..Settings::default() });
        let shape = Shape::cuboid(DVec3::splat(0.1));
        let post = w.add_body(&BodyDesc::fixed(shape, Material::STEEL, Pose::at(DVec3::Y))).unwrap();
        let mass = MassProperties {
            mass: Kilograms::new(2.5),
            inertia: [KilogramMetersSquared::new(0.01); 3],
            volume: CubicMeters::new(shape.volume().value()),
        };
        let block = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::ZERO)).with_mass(mass);
        let block = w.add_body(&BodyDesc { velocity: DVec3::NEG_Y * speed, ..block }).unwrap();
        let slider = JointDesc::new(JointKind::Slider { limits: None }, DVec3::NEG_Y, DVec3::ZERO, DVec3::Y);
        let joint = w.add_joint(post, block, &slider).unwrap();
        let stop = ExternalKind::Compliant {
            stiffness: 5.32e8,
            damping: 0.0,
            position: 0.0965,
            least: 0.0,
            most: f64::INFINITY,
        };
        let row = w.add_external_row(&[RowSide::Joint { joint, j: DVec3::X }], stop).unwrap();
        w.average_external_row(row, mean);
        let mut met = false;
        for _ in 0..12 {
            w.step();
            let (x, v) = at(&w, joint);
            met |= v > 0.0;
            // It falls 0.1 m on its way, which gives it 1.4 m/s from rest.
            assert!(v.abs() <= (speed * speed + 2.0 * 9.81 * 0.1).sqrt() * 1.001, "{speed}, {mean}: {v} at {x}");
            assert!(x > -0.0965 - 2e-3, "{speed}, {mean}: {x} past the stop");
        }
        assert!(met || speed < 5.0, "never met its stop");
    }
}
