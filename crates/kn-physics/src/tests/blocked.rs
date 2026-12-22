//! A contact along a direction a joint blocks moves nothing (the round 11b review, finding 3).

use super::sixtieth;
use kn_math::{DMat3, DQuat, DVec3};

use super::joint_here;
use crate::{BodyDesc, JointKind, JointMotion, Material, Pose, Settings, Shape, World};

/// A 1.25 mg foam lever 5 cm long and 5 mm square (the smallest part and the lightest density the core takes: 1
/// kg/m³), hinged to the world at one end, its face pressed 1 mm into a fixed plate whose normal is the hinge's axis (a
/// thrust face), in no gravity: the plate's push is along the one direction the hinge holds, so the lever stays still,
/// under 1e-6 rad/s for 10 steps, about each of 200 axes over the sphere. The review worked out that a light link's
/// `Jᵀ Ω J` along a blocked direction at a generic orientation is rounding of order `ε / m`, linear in `ε` where the
/// path walk's is quadratic, and can pass an absolute cutoff of 1e-12; about one of these axes it did (8e-11), and the
/// row's mass of 1e10 spun the lever at 7.1 rad/s.
#[test]
fn a_contact_along_a_blocked_direction_moves_nothing() {
    // The review's axis, then 199 more spread over the sphere (a Fibonacci lattice).
    let golden = core::f64::consts::PI * (3.0 - 5.0_f64.sqrt());
    for i in 0..200_u32 {
        let a = if i == 0 {
            DVec3::ONE.normalize()
        } else {
            let y = 1.0 - 2.0 * (f64::from(i) + 0.5) / 200.0;
            let r = (1.0 - y * y).sqrt();
            DVec3::new(r * (golden * f64::from(i)).cos(), y, r * (golden * f64::from(i)).sin())
        };
        let rate = lever(a);
        assert!(rate < 1e-6, "about {a}: the lever turns at {rate} rad/s");
    }
}

/// The lever about `a`: its fastest turn over 10 steps, rad/s.
fn lever(a: DVec3) -> f64 {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let e1 = a.any_orthonormal_vector();
    let turn = DQuat::from_mat3(&DMat3::from_cols(e1, a, e1.cross(a)));
    let pivot = DVec3::new(0.0, 1.0, 0.0);
    let anchor = Shape::cuboid(DVec3::splat(0.006));
    let anchor = w.add_body(&BodyDesc::fixed(anchor, Material::STEEL, Pose::at(pivot))).unwrap();
    let (length, side) = (0.05, 0.005);
    let centre = pivot + e1 * (length / 2.0);
    let lever = Shape::cuboid(DVec3::new(length, side, side));
    let foam = Material { density: kn_units::KilogramsPerCubicMeter::new(1.0), ..Material::WOOD };
    let lever = w.add_body(&BodyDesc::dynamic(lever, foam, Pose::new(centre, turn))).unwrap();
    let hinge = joint_here(&w, JointKind::Hinge { limits: None }, anchor, lever, pivot, a);
    let hinge = w.add_joint(anchor, lever, &hinge).unwrap();
    // The plate's face 1 mm above the lever's lower face along the axis, reaching past the lever's far end only.
    let plate = Shape::cuboid(DVec3::new(0.04, 0.02, 0.04));
    let plate_at = centre + e1 * 0.01 - a * (side / 2.0 - 0.001 + 0.01);
    w.add_body(&BodyDesc::fixed(plate, Material::STEEL, Pose::new(plate_at, turn))).unwrap();
    let mut fastest = 0.0_f64;
    for _ in 0..10 {
        sixtieth(&mut w);
        let Some(JointMotion::Turning { rate, .. }) = w.joint_motion(hinge) else { return f64::INFINITY };
        fastest = fastest.max(rate.value().abs());
    }
    fastest
}

/// A 1 g steel part (5 mm cube) on a vertical slider, resting on its lower stop, on a 9 kg bracket welded on a 50 t
/// turntable (a steel disc 2 m in radius) hinged to the world, turning at 0.1 rad/s; the part, 1 cm from the axis,
/// meets a fixed stop 1 mm ahead of it, square to its slider, which cannot give. (Welded instead, as the review had it, the part rides the turntable's
/// composite link, whose own response the cutoff reads.) The turntable stops on the stop. The contact's response, `r² / I`
/// through the turntable (1e-9), is 4e-13 of the part's own as a free body: a row below 1e-12 of that was taken as
/// moving nothing, and the turntable swept the part through the stop (the round 12 review, risk 8).
#[test]
fn a_light_part_on_a_heavy_turntable_stops_it_on_a_stop() {
    let mut w = World::default();
    let spin = DVec3::Y * 0.1;
    let moving = |w: &mut World, shape: Shape, at: DVec3| {
        let mut d = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(at));
        d.angular_velocity = spin;
        d.velocity = spin.cross(at);
        w.add_body(&d).unwrap()
    };
    let base =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(DVec3::Y * -0.2)));
    let base = base.unwrap();
    let disc = Shape::Cylinder { half_length: kn_units::Meters::new(0.25), radius: kn_units::Meters::new(2.0) };
    let upright = kn_math::DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    let mut d = BodyDesc::dynamic(disc, Material::STEEL, Pose::new(DVec3::Y * 0.25, upright));
    d.angular_velocity = spin;
    let table = w.add_body(&d).unwrap();
    let pivot = super::joint_here(&w, JointKind::Hinge { limits: None }, base, table, DVec3::ZERO, DVec3::Y);
    w.add_joint(base, table, &pivot).unwrap();
    let side = 0.105;
    let bracket = moving(&mut w, Shape::cuboid(DVec3::splat(side)), DVec3::Y * (0.5 + side / 2.0));
    let weld = super::joint_here(&w, JointKind::Fixed, table, bracket, DVec3::Y * 0.5, DVec3::X);
    w.add_joint(table, bracket, &weld).unwrap();
    let at = DVec3::new(0.01, 0.62, 0.0);
    let part = moving(&mut w, Shape::cuboid(DVec3::splat(0.005)), at);
    let travel = Some([kn_units::Meters::new(0.0), kn_units::Meters::new(0.01)]);
    let slide = super::joint_here(&w, JointKind::Slider { limits: travel }, bracket, part, at, DVec3::Y);
    w.add_joint(bracket, part, &slide).unwrap();
    // The stop, 1 mm ahead of the part as the table turns (it moves along −z).
    let stop = Pose::at(DVec3::new(0.01, 0.62, -0.0025 - 0.001 - 0.005));
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.01)), Material::STEEL, stop)).unwrap();
    for _ in 0..720 {
        w.step();
    }
    let (_, turning) = w.velocity(table).unwrap();
    assert!(turning.length() < 1e-3, "the turntable still turns at {} rad/s", turning.length());
    assert_eq!(w.faults(), 0);
}

/// A steel gate (2 m by 1 m, 50 mm thick, 785 kg) let down on the ground and hung there on a hinge out of plumb by 1e-5
/// to 1e-3 rad: the ground's push is all but along the hinge, so the mass the gate answers it with is its lever over that
/// hair, a billion times its own. The ground goes on bearing on it as it did, its hinge little; it bore 11.6 MN.
#[test]
fn a_gate_hung_as_it_stands_on_the_ground_pulls_little_on_its_hinge() {
    for tilt in [0.0, 1e-5, 1e-4, 1e-3] {
        let mut w = World::new(Settings::default());
        let slab = Shape::cuboid(DVec3::new(10.0, 1.0, 10.0));
        w.add_body(&BodyDesc::fixed(slab, Material::STEEL, Pose::at(DVec3::Y * -0.5))).unwrap();
        let post = Shape::cuboid(DVec3::splat(0.1));
        let post = w.add_body(&BodyDesc::fixed(post, Material::STEEL, Pose::at(DVec3::new(-1.2, 1.0, 0.0)))).unwrap();
        let gate = Shape::cuboid(DVec3::new(2.0, 1.0, 0.05));
        let gate = w.add_body(&BodyDesc::dynamic(gate, Material::STEEL, Pose::at(DVec3::Y * 0.5))).unwrap();
        for _ in 0..60 {
            w.step();
        }
        let plumb = DVec3::new(tilt, 1.0, 0.0);
        let hinge = JointKind::Hinge { limits: None };
        let hinge = joint_here(&w, hinge, post, gate, DVec3::new(-1.0, 1.0, 0.0), plumb);
        let hinge = w.add_joint(post, gate, &hinge).unwrap();
        let mut most = 0.0_f64;
        for _ in 0..240 {
            w.step();
            most = most.max(w.joint_load(hinge).unwrap().force.length());
        }
        let weight = 785.0 * 9.806_65;
        assert!(most < 1.5 * weight, "{tilt}: {most} N against {weight}");
        assert!(w.faults() == 0 && w.velocity(gate).unwrap().1.length() < 1e-3, "{tilt}");
    }
}
