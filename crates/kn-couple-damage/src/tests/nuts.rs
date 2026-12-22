//! A wheel's nuts: those tightened as they should be hold, those run up by hand let the wheel go.

use kn_math::DVec3;
use kn_physics::{BodyDesc, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_structure::{Bolt, Nut};
use kn_units::{Meters, NewtonMeters, NewtonsPerMeter, Pascals, SquareMeters};

use crate::WheelNuts;

/// A 500 kg flywheel spun at 40 rad/s on a level axle, so that its hub carries 4.9 kN round and round, on five M12 nuts at
/// `torque`.
fn wheel(torque: f64) -> (World, WheelNuts) {
    let mut w = World::default();
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY)).unwrap();
    let shape = Shape::cuboid(DVec3::new(0.7, 0.7, 500.0 / 7850.0 / 0.49));
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::IDENTITY);
    desc.angular_velocity = DVec3::Z * 40.0;
    let wheel = w.add_body(&desc).unwrap();
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::Z);
    let hub = w.add_joint(post, wheel, &hinge).unwrap();
    w.ignore_contacts(post, wheel);
    let bolt = Bolt {
        pitch: Meters::new(1.5e-3),
        pitch_diameter: Meters::new(11.026e-3),
        stress_area: SquareMeters::new(88.1e-6),
        head_radius: Meters::new(8.5e-3),
        thread_friction: 0.12,
        head_friction: 0.12,
        ultimate: Pascals::new(1_040e6),
        shear_factor: 0.5,
    };
    let nut = Nut::tightened(bolt, NewtonMeters::new(torque), NewtonsPerMeter::new(2.5e8), Meters::new(12e-3));
    (w, WheelNuts::new(hub, (5, nut), Meters::new(0.057_15), 0.15, Meters::new(0.15e-3)))
}

/// Tightened to a car's 110 N·m they hold some 40 kN and nothing the wheel does moves them; at 30 the wheel's weight is
/// carried but a brake's 1,000 N·m on and off is not; at 10 the weight alone works them loose, and the wheel drops off
/// its hub.
#[test]
fn a_wheels_nuts_hold_if_they_are_tight_and_let_it_go_if_not() {
    let mut left = Vec::new();
    for (torque, brake) in [(110.0, 1_000.0), (30.0, 0.0), (30.0, 1_000.0), (10.0, 0.0)] {
        let (mut w, mut nuts) = wheel(torque);
        let new = nuts.nut.preload().value();
        let mut off = None;
        for n in 0..4_800 {
            w.step();
            let brake = if n % 120 < 60 { brake } else { -brake };
            if nuts.step(&mut w, NewtonMeters::new(brake), 100.0) {
                off = Some(n);
            }
        }
        println!(
            "{torque} N·m: {:.2} of its clamp left, {off:?}, holds {:.0} N",
            nuts.nut.preload().value() / new,
            nuts.holds().value()
        );
        assert_eq!(w.faults(), 0);
        left.push((nuts.nut.preload().value() / new, off));
    }
    assert!(left[0] == (1.0, None) && left[1] == (1.0, None), "{left:?}");
    assert!(left[2].0 < 0.95 && left[3].1.is_some(), "{left:?}");
}
