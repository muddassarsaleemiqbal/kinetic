//! What a body weighs to those who ask: struck where it is one of several welded together, and cut to another shape.

use kn_math::DVec3;
use kn_units::KilogramsPerMeter;

use super::joint_here;
use crate::{
    Anchor, Assembly, BodyDesc, JointError, JointKind, Material, Part, Payload, Pose, RopeDesc, Settings, Shape, World,
};

/// Two 0.2 m steel cubes welded end to end, struck across at the far end of one, answer with the mass a bar of both does
/// there, `1 / (1/m + d² / I)` with `d` from the bar's middle (Meriam and Kraige, *Dynamics*, section 6/8): the lever was
/// taken from the struck cube's own middle, half of what it is, and the bar answered 1.9 times too heavy.
#[test]
fn a_welded_body_is_struck_at_the_wholes_lever() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let cube = Shape::cuboid(DVec3::splat(0.2));
    let [a, b] =
        [-0.1, 0.1].map(|x| w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::X * x))).unwrap());
    let weld = joint_here(&w, JointKind::Fixed, a, b, DVec3::ZERO, DVec3::X);
    w.add_joint(a, b, &weld).unwrap();
    w.step();
    let m = 2.0 * Material::STEEL.density.value() * 0.008;
    let about = m * (0.4 * 0.4 + 0.2 * 0.2) / 12.0;
    let bar = 1.0 / (1.0 / m + 0.2 * 0.2 / about);
    let met = w.struck_mass(b, DVec3::X * 0.2, DVec3::Y).unwrap().value();
    assert!((met - bar).abs() < 1e-9 * bar, "it answers with {met} kg for {bar}");
}

/// A box cut to its right half weighs half of what it did, with the half's own moments about its middle: only the
/// thousandth of it kept at the body's origin was told.
#[test]
fn a_body_cut_in_half_weighs_half() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let steel = Material::STEEL;
    let whole =
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::new(0.4, 0.2, 0.2)), steel, Pose::IDENTITY)).unwrap();
    let half = Part::new(Shape::cuboid(DVec3::splat(0.2)), DVec3::X * 0.1);
    assert!(w.reshape(whole, &Assembly::of(&[(half, steel)]).unwrap()));
    for _ in 0..2 {
        let is = w.mass(whole).unwrap();
        let m = steel.density.value() * 0.008;
        assert!((is.mass.value() - m).abs() < 1e-12 * m, "{} kg for {m}", is.mass.value());
        for i in is.inertia {
            let own = m * 0.04 / 6.0;
            assert!((i.value() - own).abs() < 1e-9 * own, "{} kg m² for {own}", i.value());
        }
        w.step();
    }
}

/// A light block that carries a load is pressed on the floor by 40 times its weight, all in one step: that step is split
/// as it is for a block of that weight that carries none.
#[test]
fn a_laden_block_pressed_hard_splits_its_step_at_once() {
    let took = |laden: bool| {
        let mut w = World::default();
        super::ground(&mut w);
        let cube = Shape::cuboid(DVec3::splat(0.1));
        let b = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::Y * 0.05))).unwrap();
        if laden {
            assert!(w.set_body_payload(b, Payload::point(kn_units::Kilograms::new(1.0), DVec3::ZERO), DVec3::ZERO));
        }
        let weight = w.settings().gravity.length() * (Material::STEEL.density.value() * 0.001 + f64::from(laden));
        w.apply_force(b, DVec3::Y * (-40.0 * weight), DVec3::Y * 0.05);
        w.step();
        w.substeps_last()
    };
    assert!(took(false) > Settings::default().substeps.max(1));
    assert_eq!(took(true), took(false));
}

/// A rope whose mass a metre is no number, or less than none, is refused as its other sizes are.
#[test]
fn a_rope_of_no_weight_at_all_is_refused() {
    let mut w = World::default();
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::IDENTITY)).unwrap();
    let cube = Shape::cuboid(DVec3::splat(0.2));
    let load = w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::Y * -3.0))).unwrap();
    let mut desc = RopeDesc {
        start: (post, Anchor::Point(DVec3::Y * -0.5)),
        sheaves: Vec::new(),
        end: (load, DVec3::Y * 0.1),
        diameter: kn_units::Meters::new(0.01),
        mass: KilogramsPerMeter::new(f64::NAN),
        stiffness: kn_units::Newtons::new(1e6),
        retardation: kn_units::Seconds::new(0.0),
        tension: kn_units::Newtons::new(0.0),
    };
    for mass in [f64::NAN, f64::INFINITY, -1.0] {
        desc.mass = KilogramsPerMeter::new(mass);
        assert_eq!(w.add_rope(&desc).unwrap_err(), JointError::BadRope);
    }
    desc.mass = KilogramsPerMeter::new(0.4);
    assert!(w.add_rope(&desc).is_ok());
}
