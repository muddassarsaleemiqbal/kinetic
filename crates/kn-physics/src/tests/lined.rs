//! Rows that follow the line between two bodies' points (`World::follow_external_row`, `kn-constraint`'s
//! `external/line.rs`).

use kn_math::DVec3;
use kn_units::Seconds;

use crate::{BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Pose, RowSide, Settings, Shape, World};

/// How fast the pair whirls, rad/s.
const WHIRL: f64 = 10.0;

/// Two 0.2 m steel cubes, 1 m apart and whirling about each other, on a spring that beats at 8 Hz, stretched as much as holds
/// them so; the spring's stiffness and its rest.
fn pair(substeps: u32) -> (World, [BodyId; 2], ExternalRowId, [f64; 2]) {
    let mut w = World::new(Settings {
        gravity: DVec3::ZERO,
        step: Seconds::new(f64::from(substeps) / 240.0),
        substeps: usize::try_from(substeps).unwrap(),
        ..Settings::default()
    });
    let shape = Shape::cuboid(DVec3::splat(0.2));
    let mass = crate::MassProperties::of(&shape, &Material::STEEL).mass.value();
    let bodies = [-0.5, 0.5].map(|x| {
        let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::X * x));
        desc.velocity = DVec3::Y * (WHIRL * x);
        w.add_body(&desc).unwrap()
    });
    let beats = 2.0 * core::f64::consts::PI * 8.0;
    let stiffness = 0.5 * mass * beats * beats;
    let stretch = 0.5 * mass * WHIRL * WHIRL / stiffness;
    let side = |body: usize, force: DVec3, x: f64| RowSide::Body {
        body: bodies[body],
        force,
        point: DVec3::X * x,
        moment: DVec3::ZERO,
    };
    let kind = ExternalKind::Compliant {
        stiffness,
        damping: 0.0,
        position: stretch,
        least: f64::NEG_INFINITY,
        most: f64::INFINITY,
    };
    let row = w.add_external_row(&[side(0, -DVec3::X, -0.5), side(1, DVec3::X, 0.5)], kind).unwrap();
    assert!(w.average_external_row(row, true));
    (w, bodies, row, [stiffness, 1.0 - stretch])
}

/// How far apart the two stand, m, and their energy with the spring's, J.
fn has(w: &World, bodies: [BodyId; 2], [stiffness, rest]: [f64; 2]) -> (f64, f64) {
    let [a, b] = bodies.map(|b| w.pose(b).unwrap().position);
    let apart = (b - a).length();
    let moving: f64 =
        bodies.iter().map(|&b| 0.5 * w.mass(b).unwrap().mass.value() * w.velocity(b).unwrap().0.length_squared()).sum();
    (apart, moving + 0.5 * stiffness * (apart - rest) * (apart - rest))
}

/// Two cubes that whirl about each other on a spring stay as far apart as they were and keep their energy for ten
/// seconds and sixteen turns, at one substep a step and at four, though the spring is set once: its row turns with them.
#[test]
fn a_spring_turns_with_the_two_it_joins() {
    for substeps in [1, 4] {
        let (mut w, bodies, row, spring) = pair(substeps);
        assert!(w.follow_external_row(row, true));
        let (_, first) = has(&w, bodies, spring);
        for _ in 0..(2_400 / substeps) {
            w.step();
            let (apart, now) = has(&w, bodies, spring);
            assert!((apart - 1.0).abs() < 1e-4, "{substeps}: {apart} m apart");
            assert!((now / first - 1.0).abs() < 1e-4, "{substeps}: {now} J of {first}");
        }
        let position = w.external_row_position(row).unwrap();
        let (apart, _) = has(&w, bodies, spring);
        assert!((position - (apart - spring[1])).abs() < 1e-9, "{position} m, {apart} m apart");
    }
}

/// Only a row between two bodies, along the way between its points, can follow it.
#[test]
fn a_row_off_the_line_does_not_follow_it() {
    let (mut w, [a, b], row, _) = pair(1);
    let on = |body, force, x| RowSide::Body { body, force, point: DVec3::X * x, moment: DVec3::ZERO };
    let spring = ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: -1.0, most: 1.0 };
    let aslant = w.add_external_row(&[on(a, -DVec3::Y, -0.5), on(b, DVec3::Y, 0.5)], spring).unwrap();
    let alone = w.add_external_row(&[on(b, DVec3::X, 0.5)], spring).unwrap();
    assert!(!w.follow_external_row(aslant, true) && !w.follow_external_row(alone, true));
    assert_eq!(w.refused(), 2_u64);
    assert!(w.follow_external_row(row, true) && w.follow_external_row(row, false));
}

/// An arm that swings about its hinge, a taut spring between its end and the hinge's own middle: the spring's pull goes through
/// the hinge and turns the arm no way, so in ten seconds, at 0.03 rad a step, it loses and gains a thousandth of its energy at
/// the most. Its pull laid along the way halfway through the step, but through where the arm ended it, sped the arm up by a
/// tenth of its energy a second (decisions §1228).
#[test]
fn a_spring_through_a_hinge_does_not_turn_it() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, substeps: 1, ..Settings::default() });
    let post =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::ZERO))).unwrap();
    let mut desc =
        BodyDesc::dynamic(Shape::cuboid(DVec3::new(0.1, 0.6, 0.1)), Material::STEEL, Pose::at(-DVec3::Y * 0.3));
    desc.angular_velocity = DVec3::Z * WHIRL;
    desc.velocity = DVec3::X * (0.3 * WHIRL);
    let arm = w.add_body(&desc).unwrap();
    let hinge = super::joint_here(&w, crate::JointKind::Hinge { limits: None }, post, arm, DVec3::ZERO, DVec3::Z);
    w.add_joint(post, arm, &hinge).unwrap();
    w.ignore_contacts(post, arm);
    let on = |body, force, y| RowSide::Body { body, force, point: DVec3::Y * y, moment: DVec3::ZERO };
    let spring = ExternalKind::Compliant {
        stiffness: 3.6e6,
        damping: 0.0,
        position: 0.02,
        least: f64::NEG_INFINITY,
        most: f64::INFINITY,
    };
    let row = w.add_external_row(&[on(post, DVec3::Y, 0.0), on(arm, -DVec3::Y, -0.6)], spring).unwrap();
    assert!(w.average_external_row(row, true) && w.follow_external_row(row, true));
    let spin = |w: &World| w.velocity(arm).unwrap().1.z;
    for n in 0..2_400 {
        w.step();
        assert!((spin(&w) / WHIRL - 1.0).abs() < 5e-4, "step {n}: {} rad/s", spin(&w));
    }
}
