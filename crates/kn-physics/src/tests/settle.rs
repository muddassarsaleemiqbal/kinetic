//! Settling and sleep (`docs/decisions.md` §37): what they must never do (bodies that should move are not put to
//! sleep, a held body does not creep, a woken pile behaves and settles again without gaining energy), and that a pile
//! does sleep.

use super::{ground, sixtieth};
use kn_math::{DQuat, DVec3};

use crate::{BodyDesc, BodyId, Material, Pose, Shape, World};

const G: f64 = 9.806_65;

/// A box standing on one bottom edge, tipped `past` radians beyond its balance, topples: its centre of mass is outside
/// its support, and an inverted pendulum about the edge leaves rest exponentially at `λ = √(m g d / I_edge)` (Meriam
/// and Kraige, *Dynamics*, rotation about a fixed axis): 4.8 /s for this 0.2 × 0.6 m box. Tipped 5 mrad past, its
/// points move under 5 cm/s for the first 0.5 s, which a velocity test alone (the core's and Box2D's) reads as rest;
/// the window sees its corners go 2 mm in 0.3 s.
#[test]
fn a_box_tipped_just_past_its_edge_topples() {
    for past in [0.005, 0.02] {
        let mut w = World::default();
        ground(&mut w);
        let (half_w, half_h): (f64, f64) = (0.1, 0.3);
        let balance = (half_w / half_h).atan();
        let tilt = DQuat::from_rotation_z(-(balance + past));
        let edge = DVec3::new(half_w, 0.0, 0.0);
        let centre = edge + tilt * DVec3::new(-half_w, half_h, 0.0);
        let shape = Shape::cuboid(DVec3::new(2.0 * half_w, 2.0 * half_h, 0.2));
        let b = w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new(centre, tilt))).unwrap();
        for _ in 0..180 {
            sixtieth(&mut w);
        }
        let up = w.pose(b).unwrap().rotation * DVec3::Y;
        assert!(up.y.abs() < 0.1 && up.x > 0.9, "tipped {past} rad past: its axis ended at {up}, not lying toward +x");
    }
}

/// A steel box on a concrete slope 1° steeper than its friction angle (μ = 0.6, 31.0°) slides from rest at
/// `a = g (sin θ − μ cos θ)`, 0.21 m/s² at 32°, so it goes 0.93 m in 3 s; it is slow at first (0.1 m/s at 0.5 s)
/// and must not be put to sleep. Within 10 %.
#[test]
fn a_box_on_a_slope_just_past_its_friction_slides_on() {
    let theta = 32_f64.to_radians();
    let mut w = World::default();
    let tilt = DQuat::from_rotation_z(theta);
    w.add_body(&BodyDesc::fixed(
        Shape::cuboid(DVec3::new(40.0, 1.0, 4.0)),
        Material::CONCRETE,
        Pose::new(DVec3::ZERO, tilt),
    ))
    .unwrap();
    let normal = tilt * DVec3::Y;
    let start = normal * 0.7;
    let b = w
        .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), Material::STEEL, Pose::new(start, tilt)))
        .unwrap();
    for _ in 0..180 {
        sixtieth(&mut w);
    }
    let moved = w.pose(b).unwrap().position - start;
    let along = (moved - normal * moved.dot(normal)).length();
    let mu = (Material::STEEL.friction * Material::CONCRETE.friction).sqrt();
    let expected = 0.5 * G * (theta.sin() - mu * theta.cos()) * 9.0;
    assert!((along - expected).abs() < 0.1 * expected, "slid {along} m in 3 s, {expected} m expected");
    assert!(!w.is_asleep(b), "a sliding box fell asleep");
}

/// A steel box on a 20° concrete slope, well within its friction, holds: under 0.5 mm along the slope in 3 s, and it
/// falls asleep.
#[test]
fn a_box_on_a_slope_within_its_friction_holds_and_sleeps() {
    let theta = 20_f64.to_radians();
    let mut w = World::default();
    let tilt = DQuat::from_rotation_z(theta);
    w.add_body(&BodyDesc::fixed(
        Shape::cuboid(DVec3::new(10.0, 1.0, 10.0)),
        Material::CONCRETE,
        Pose::new(DVec3::ZERO, tilt),
    ))
    .unwrap();
    let normal = tilt * DVec3::Y;
    let start = normal * 0.7;
    let b = w
        .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), Material::STEEL, Pose::new(start, tilt)))
        .unwrap();
    for _ in 0..180 {
        sixtieth(&mut w);
    }
    let moved = w.pose(b).unwrap().position - start;
    let along = (moved - normal * moved.dot(normal)).length();
    assert!(along < 5e-4, "crept {along} m in 3 s");
    assert!(w.is_asleep(b), "a resting box stayed awake");
}

/// A log-cabin pile of scene G's members (240 × 80 × 80 mm steel), four layers of three, the members of a layer 85 mm
/// apart so that they lie beside one another and not through one another. They were 65 mm apart, 15 mm inside their
/// neighbours, and the engine spent the whole run pushing them apart; while a tree under the sleep speed counted as
/// still whatever its points did, that push was frozen after half a second and nobody saw it. Once the window decides
/// instead (§1417), it ran on, and a 2 kg block dropped on the pile walked the top bar 198 mm sideways and over the
/// edge. The pile was never meant to start inside itself. With four in a layer the outer two of the top one had their
/// middles 7.5 mm past the ends of what they lay on, and fell off: the test read a heap (§1580).
pub(super) fn cabin(w: &mut World) -> Vec<BodyId> {
    let size = DVec3::new(0.24, 0.08, 0.08);
    let mut out = Vec::new();
    for layer in 0..4 {
        let turn = if layer % 2 == 0 { DQuat::IDENTITY } else { DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2) };
        for k in 0..3 {
            let off = (f64::from(k) - 1.0) * 0.085;
            let at = if layer % 2 == 0 { DVec3::new(0.0, 0.0, off) } else { DVec3::new(off, 0.0, 0.0) };
            let pose = Pose::new(at + DVec3::Y * (0.0405 + 0.081 * f64::from(layer)), turn);
            out.push(w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, pose)).unwrap());
        }
    }
    out
}

/// A resting pile sleeps; a 2 kg block dropped on it from 0.1 m wakes it, the pile never holds more energy than the
/// block brought (no gain), and it settles and sleeps again within 3 s, its members within 2 cm of where they lay.
#[test]
fn a_woken_pile_takes_the_blow_and_sleeps_again() {
    let mut w = World::default();
    ground(&mut w);
    let members = cabin(&mut w);
    let put: Vec<_> = members.iter().map(|&m| (m, w.pose(m).unwrap().position)).collect();
    for _ in 0..180 {
        sixtieth(&mut w);
    }
    assert_eq!(w.counts().1, 0, "the pile did not fall asleep in 3 s");
    super::stands(&w, &put, 0.01);
    let rest: Vec<DVec3> = members.iter().map(|&m| w.pose(m).unwrap().position).collect();
    let top = rest.iter().map(|p| p.y).fold(0.0, f64::max) + 0.04;
    let side = 0.1;
    let mass = 2.0;
    let drop = 0.1;
    let block = BodyDesc::dynamic(
        Shape::cuboid(DVec3::splat(side)),
        Material::STEEL,
        Pose::at(DVec3::new(0.0, top + drop + side / 2.0, 0.0)),
    )
    .with_mass(kn_body::MassProperties {
        mass: kn_units::Kilograms::new(mass),
        inertia: [kn_units::KilogramMetersSquared::new(mass * side * side / 6.0); 3],
        volume: kn_units::CubicMeters::new(side * side * side),
    });
    w.add_body(&block).unwrap();
    let brought = mass * G * (drop + 0.2);
    let mut woken = false;
    let mut most: f64 = 0.0;
    for _ in 0..240 {
        sixtieth(&mut w);
        woken |= w.counts().1 > 1;
        most = most.max(w.kinetic_energy().value());
    }
    assert!(woken, "the block never woke the pile");
    assert!(most <= brought, "the pile held {most} J, more than the {brought} J the block brought");
    assert_eq!(w.counts().1, 0, "the pile and block did not sleep again within 3 s of the blow");
    for (m, r) in members.iter().zip(&rest) {
        let d = (w.pose(*m).unwrap().position - *r).length();
        assert!(d < 0.02, "a member moved {d} m");
    }
}

/// A sleeping tower of six 0.3 m boxes knocked out at its base by a 20 kg ball at 8 m/s falls whole: the wake spreads
/// up it as its boxes move, so the top box comes down with the rest (its base gone, by about a box) and never hangs.
#[test]
fn a_sleeping_tower_knocked_at_its_base_falls_whole() {
    for machine in [false, true] {
        knock_tower(machine);
    }
}

fn knock_tower(machine: bool) {
    let mut w = World::default();
    w.set_machine_solver(machine);
    ground(&mut w);
    let s = 0.3;
    let boxes: Vec<BodyId> = (0..6)
        .map(|k| {
            let at = DVec3::new(0.0, s / 2.0 + 0.0005 + f64::from(k) * (s + 0.0005), 0.0);
            w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(s)), Material::WOOD, Pose::at(at))).unwrap()
        })
        .collect();
    for _ in 0..180 {
        sixtieth(&mut w);
    }
    assert_eq!(w.counts().1, 0, "the tower did not fall asleep");
    let top = *boxes.last().unwrap();
    let y0 = w.pose(top).unwrap().position.y;
    let mut ball = BodyDesc::dynamic(
        Shape::Sphere { radius: kn_units::Meters::new(0.1) },
        Material::STEEL,
        Pose::at(DVec3::new(-0.6, s / 2.0, 0.0)),
    );
    ball.velocity = DVec3::new(8.0, 0.0, 0.0);
    w.add_body(&ball).unwrap();
    // Free fall of the top box's own height drop: it must be coming down within 0.3 s of the blow.
    for _ in 0..18 {
        sixtieth(&mut w);
    }
    assert!(!w.is_asleep(top), "the top box still sleeps 0.3 s after the blow");
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    let y = w.pose(top).unwrap().position.y;
    assert!(y < y0 - 0.8 * s, "the top box is at {y} m, from {y0} m: it did not come down");
}
