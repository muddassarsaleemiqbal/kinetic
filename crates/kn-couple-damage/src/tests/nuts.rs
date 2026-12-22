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

/// A truck's: ten M22 on a 335 mm circle, two wheels' 24 mm under them, run up by hand under split pins so that they never come off. Under 45 kN they
/// slip, and the weakest stud breaks after `2 × 10⁶ (0.93 σ_A / σ)³` turns: `σ_A` 44.1 MPa and `σ = 16 Q ℓ / π d³` with a tenth of the load each. The next
/// comes sooner, and the last lets the wheel go within another two thirds of that. Tight, none tires.
#[test]
fn a_loose_truck_wheel_breaks_its_studs_one_after_another() {
    let bolt = Bolt {
        pitch: Meters::new(1.5e-3),
        pitch_diameter: Meters::new(21.026e-3),
        stress_area: SquareMeters::new(333e-6),
        head_radius: Meters::new(15e-3),
        thread_friction: 0.12,
        head_friction: 0.12,
        ultimate: Pascals::new(1_040e6),
        shear_factor: 0.5,
    };
    let run = |torque: f64| {
        let (mut w, car) = wheel(0.0);
        let nut = Nut::tightened(bolt, NewtonMeters::new(torque), NewtonsPerMeter::new(6e8), Meters::new(22e-3));
        let nut = nut.with_lock(NewtonMeters::new(f64::INFINITY));
        let mut nuts = WheelNuts::new(car.hub, (10, nut), Meters::new(0.1675), 0.15, Meters::new(0.5e-3));
        nuts.grip = Meters::new(0.024);
        let body = w.joint_bodies(nuts.hub).unwrap().1;
        let (mut turns, mut broke) = (0.0, Vec::new());
        for _ in 0..240 * 60 {
            let at = w.pose(body).unwrap().position;
            w.apply_force(body, DVec3::NEG_Y * (45e3 - 500.0 * 9.806_65), at);
            w.step();
            let whole = nuts.whole();
            let off = nuts.step(&mut w, NewtonMeters::new(0.0), 2_000.0);
            turns += 40.0 / 240.0 / core::f64::consts::TAU * 2_000.0;
            broke.extend((nuts.whole()..whole).map(|_| turns));
            if off {
                break;
            }
        }
        (broke, nuts)
    };
    let (none, tight) = run(600.0);
    assert!(none.is_empty() && tight.whole() == 10 && tight.holds().value() > 45e3);
    let (broke, _) = run(0.0);
    let d = (4.0 * 333e-6_f64 / core::f64::consts::PI).sqrt();
    let bends = 16.0 * 4.5e3 * 0.024 / (core::f64::consts::PI * d.powi(3));
    let hand = 2e6 * (0.93 * 0.85e6 * (150.0 / 22.0 + 45.0) / bends).powi(3);
    println!("{:.0} MPa, by hand {hand:.0} turns; broke at {broke:.0?}", bends / 1e6);
    assert_eq!(broke.len(), 10);
    assert!((broke[0] / hand - 1.0).abs() < 0.02, "{} turns, {hand} by hand", broke[0]);
    assert!(broke.windows(2).skip(1).all(|w| w[1] - w[0] <= broke[1] - broke[0] + 1.0));
    assert!(broke[9] < 1.7 * broke[0]);
}
