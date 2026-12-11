//! The core refuses what a player cannot build (`crate::limits`; owner, 2026-12-11).

use kn_math::DVec3;
use kn_units::KilogramsPerCubicMeter;

use crate::limits::BodyError;
use crate::*;

fn of_density(density: f64) -> Material {
    Material { density: KilogramsPerCubicMeter::new(density), ..Material::STEEL }
}

/// A 4 mm part is refused and a 5 mm one taken; osmium (22,590 kg/m³) and a 1 kg/m³ foam are taken, and 23,000 and
/// 0.5 kg/m³ refused; a body given 500 kg in a 0.05 m box (4e6 kg/m³) is refused; and a joint between a 1 kg and a
/// 10 t body (a ratio of 10,000) is made, but between a 1 kg and a 10.1 t one refused.
#[test]
fn bodies_and_joints_outside_real_ranges_are_refused() {
    let mut w = World::new(Settings::default());
    let at = Pose::IDENTITY;
    let small = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::new(0.1, 0.004, 0.1)), Material::STEEL, at));
    assert!(matches!(small, Err(BodyError::TooSmall { .. })), "{small:?}");
    assert!(w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::new(0.1, 0.005, 0.1)), Material::STEEL, at)).is_ok());
    let cube = Shape::cuboid(DVec3::splat(0.1));
    for (density, taken) in [(22_590.0, true), (1.0, true), (23_000.0, false), (0.5, false)] {
        let made = w.add_body(&BodyDesc::dynamic(cube, of_density(density), at));
        assert_eq!(made.is_ok(), taken, "{density} kg/m³: {made:?}");
    }
    let mass = MassProperties::of(&Shape::cuboid(DVec3::splat(0.4)), &Material::STEEL);
    let mass = MassProperties { mass: kn_units::Kilograms::new(500.0), ..mass };
    let dense = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, at).with_mass(mass));
    assert!(matches!(dense, Err(BodyError::Density { .. })), "{dense:?}");
    // A 1 kg body: a 0.1 m cube of 1,000 kg/m³. 10 t and 10.1 t: 1 m cubes.
    let light = w.add_body(&BodyDesc::dynamic(cube, of_density(1_000.0), at)).unwrap();
    for (tonnes, made) in [(10.0, true), (10.1, false)] {
        let heavy = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), of_density(tonnes * 1e3), at)).unwrap();
        let joint = w.add_joint(light, heavy, &JointDesc::new(JointKind::Ball, DVec3::ZERO, DVec3::ZERO, DVec3::X));
        assert_eq!(joint.is_ok(), made, "{tonnes} t: {joint:?}");
        if !made {
            assert_eq!(joint, Err(JointError::MassRatio));
        }
    }
}
