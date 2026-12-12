//! Joint stops: a stop's row is there whenever the step could reach the stop.

use kn_math::DVec3;
use kn_units::Meters;

use crate::{BodyDesc, JointKind, Material, Pose, Settings, Shape, World};

/// The round 15 review's finding 5: two equal steel rotors, each hinged about x to its own post, geared 1:1 the same
/// way, no gravity; the first at rest with its upper stop at `stop`, the second turning at 57.6 rad/s (0.24 rad a 240
/// Hz step, under the 0.25 rad that splits a step). The first's free motion leaves it at zero, outside the stop
/// rows' 0.1 rad margin, so it had no stop row: the coupling took both to 28.8 rad/s and 0.12 rad, 0.01 rad past
/// the stop. A coupled joint keeps its stop rows: the first stays at or inside its stop from the first step, with
/// the stop just outside the margin and just inside it.
#[test]
fn a_coupling_does_not_turn_a_joint_past_its_stop() {
    use crate::{CouplingDesc, JointMotion};
    use kn_units::Radians;
    for stop in [0.11, 0.099] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let rotor = |w: &mut World, z: f64, limits: Option<[Radians; 2]>, spin: f64| {
            let at = DVec3::new(0.0, 2.0, z);
            let post = Shape::cuboid(DVec3::splat(0.1));
            let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(at - DVec3::X * 0.2))).unwrap();
            let shape = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(0.05) };
            let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at));
            desc.angular_velocity = DVec3::X * spin;
            let body = w.add_body(&desc).unwrap();
            let d = super::joint_here(w, JointKind::Hinge { limits }, post, body, at - DVec3::X * 0.1, DVec3::X);
            w.add_joint(post, body, &d).unwrap()
        };
        let a = rotor(&mut w, 0.0, Some([Radians::new(-1.0), Radians::new(stop)]), 0.0);
        let b = rotor(&mut w, 1.0, None, 57.6);
        w.add_coupling(&CouplingDesc { terms: vec![(a, 1.0), (b, -1.0)] }).unwrap();
        for n in 0..4 {
            w.step();
            let Some(JointMotion::Turning { angle, .. }) = w.joint_motion(a) else { panic!("not a hinge") };
            assert!(angle.value() <= stop + 1e-9, "stop {stop}, step {n}: the first rotor at {} rad", angle.value());
        }
    }
}

/// The round 16 review's finding 4: a coupling also moves the joints it does not name. Three frictionless 0.1 m
/// carriages in no gravity, sliding along x: A (1 kg) on a fixed post, its upper stop at `stop`; B (1 kg) on A; C
/// (4 kg) on a post of its own, moving at −57.6 m/s. B's travel on A is geared 1:1 to C's. A and B start at rest, so
/// their momentum stays zero (`v_A = −q̇_B / 2`), B's travel has an effective mass of 0.5 kg, and the coupling takes
/// both to −51.2 m/s: A would move 0.1067 m in the first 240 Hz step. Its own free motion leaves it at zero, outside
/// the stop rows' 0.1 m margin, and only B's joint is the coupling's, so A had no stop row and passed it. A stays at
/// or inside its stop from the first step, the stop just outside the margin and just inside it, and the ratio holds.
#[test]
fn a_coupling_does_not_drive_another_joint_past_its_stop() {
    use crate::{CouplingDesc, JointMotion};
    for stop in [0.105, 0.099] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let ice = |kg: f64| Material {
            density: kn_units::KilogramsPerCubicMeter::new(kg / 1e-3),
            friction: 0.0,
            ..Material::STEEL
        };
        let post = |w: &mut World, at: DVec3| {
            w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at))).unwrap()
        };
        let cart = |w: &mut World, at: DVec3, kg: f64, v: f64| {
            let mut d = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), ice(kg), Pose::at(at));
            d.velocity = DVec3::X * v;
            w.add_body(&d).unwrap()
        };
        let slide = |w: &mut World, a, b, at: DVec3, limits: Option<[Meters; 2]>| {
            let d = super::joint_here(w, JointKind::Slider { limits }, a, b, at, DVec3::X);
            w.add_joint(a, b, &d).unwrap()
        };
        let (p, q) = (post(&mut w, DVec3::new(0.0, 2.0, 0.0)), post(&mut w, DVec3::new(0.0, 2.0, 2.0)));
        let a = cart(&mut w, DVec3::new(0.0, 2.0, 0.5), 1.0, 0.0);
        let b = cart(&mut w, DVec3::new(0.0, 2.0, 1.0), 1.0, 0.0);
        let c = cart(&mut w, DVec3::new(0.0, 2.0, 2.5), 4.0, -57.6);
        for body in [p, q, a, b, c] {
            w.set_group(body, 1);
        }
        let ja = slide(&mut w, p, a, DVec3::new(0.0, 2.0, 0.25), Some([Meters::new(-1.0), Meters::new(stop)]));
        let jb = slide(&mut w, a, b, DVec3::new(0.0, 2.0, 0.75), None);
        let jc = slide(&mut w, q, c, DVec3::new(0.0, 2.0, 2.25), None);
        w.add_coupling(&CouplingDesc { terms: vec![(jb, 1.0), (jc, -1.0)] }).unwrap();
        let travel = |w: &World, j| match w.joint_motion(j) {
            Some(JointMotion::Sliding { travel, .. }) => travel.value(),
            _ => f64::NAN,
        };
        for n in 0..4 {
            w.step();
            let (xa, xb, xc) = (travel(&w, ja), travel(&w, jb), travel(&w, jc));
            assert!(xa <= stop + 1e-9, "stop {stop}, step {n}: A at {xa} m");
            assert!((xb - xc).abs() < 1e-9, "stop {stop}, step {n}: B at {xb} m, C at {xc} m");
        }
    }
}
