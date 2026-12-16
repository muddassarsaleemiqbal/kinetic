//! A joint's own spring, undamped: it should ring, not lose its energy to the integrator (#71). A sprung joint the
//! contacts push on must not gain energy either (#43).

use kn_math::{DQuat, DVec3};

use super::joint_here;
use crate::{BodyDesc, Compliance, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::Meters;

/// The issue's disc: a 0.1 m steel disc, 40 mm thick (I = ½ m r² ≈ 0.0493 kg m²), on an undamped 50 N·m/rad hinge
/// spring to a fixed anchor (ω = 31.8 rad/s), no gravity, started at 60 rad/s at the spring's rest (89 J). An
/// undamped linear spring keeps `½ I θ̇² + ½ k θ²`: at every step of 2 s (ten periods) it stays within 1 % of its
/// start. Backward Euler on the spring damps it at `ζ = h ω / 2`, about 0.066 at 240 Hz, and loses nearly all of it
/// (Hairer, Lubich and Wanner, *Geometric Numerical Integration*, 2nd ed., 2006, section VI.3).
#[test]
fn an_undamped_joint_spring_keeps_its_energy() {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let anchor =
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), Material::STEEL, Pose::IDENTITY)).unwrap();
    let shape = Shape::Cylinder { half_length: kn_units::Meters::new(0.02), radius: kn_units::Meters::new(0.1) };
    let mass = Material::STEEL.density.value() * shape.volume().value();
    let inertia = 0.5 * mass * 0.1 * 0.1;
    let (k, rate) = (50.0, 60.0);
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.3, 0.0, 0.0)));
    desc.angular_velocity = DVec3::X * rate;
    let disc = w.add_body(&desc).unwrap();
    w.ignore_contacts(anchor, disc);
    let spring = Compliance { angular_stiffness: kn_units::NewtonMetersPerRadian::new(k), ..Compliance::default() };
    let hinge = joint_here(&w, JointKind::Hinge { limits: None }, anchor, disc, DVec3::new(0.3, 0.0, 0.0), DVec3::X)
        .with_compliance(spring);
    w.add_joint(anchor, disc, &hinge).unwrap();
    let start = 0.5 * inertia * rate * rate;
    let (mut angle, mut was) = (0.0_f64, 0.0_f64);
    let mut worst: f64 = 0.0;
    for step in 0..480 {
        w.step();
        let up = w.pose(disc).unwrap().rotation * DVec3::Y;
        let now = up.z.atan2(up.y);
        let mut turn = now - was;
        if turn > std::f64::consts::PI {
            turn -= std::f64::consts::TAU;
        } else if turn < -std::f64::consts::PI {
            turn += std::f64::consts::TAU;
        }
        (angle, was) = (angle + turn, now);
        let om = w.velocity(disc).unwrap().1.x;
        let energy = 0.5 * inertia * om * om + 0.5 * k * angle * angle;
        worst = worst.max((energy / start - 1.0).abs());
        assert!((energy / start - 1.0).abs() < 0.01, "step {step}: energy {energy:.3} J of {start:.3} J");
    }
    eprintln!("undamped spring: worst energy change {worst:.3e}");
}

/// A chain the stress gate's fuzzer drew (seed 100096; issue #43), cut to three of its links with `KN_FZ_FROM=26
/// KN_FZ_KEEP=29`, falling freely: a 40 g, 0.98 m capsule (radius 76 mm), welded to a 2.8 g, 6 mm box, and on a ball
/// sprung at 1.37e5 N·m/rad and damped at 6.7 N·m·s/rad a 0.17 kg plate, 3 cm along the chain and 31 cm across it.
/// The plate starts 0.6 mm inside the capsule's end, within the 1 mm a built machine may overlap, a few millimetres
/// from the ball, so the contact can push it out only by turning the ball against its spring. A chain falling in
/// uniform gravity has no outside force to gain energy from: its kinetic and potential energy must stay within 1 mJ of
/// their start through 40 steps, at 240 Hz with one substep and at 60 Hz with four. The contact pushes the overlap out
/// at its soft step's rate whatever the spring (5.0 mrad of turn in the first step at 1e3, 1e4 and 1.37e5 N·m/rad),
/// because a soft row's stiffness is its effective mass times `ω²` and the spring's armature is in that mass: the push
/// winds the spring to 0.09 rad (550 J held), and the jammed pair leaks it as speed, 0.19 J by step 40 at 240 Hz and
/// 0.30 J at 60 Hz (decisions §104, §106). Without the spring it gains 6 µJ. Ignored until a contact's stiffness is
/// its material's rather than its mass's (#67): the split for a pressed body (decisions §125) makes a lone body's
/// contacts stiffer, and this one is too stiff already, on a link.
#[test]
#[ignore = "#43, #67: a soft contact's stiffness scales with the sprung joint's armature, so it winds the spring (decisions §106)"]
fn a_falling_chain_jammed_on_a_sprung_ball_gains_no_energy() {
    let spring = Compliance {
        angular_stiffness: kn_units::NewtonMetersPerRadian::new(136_552.960_586_887_9),
        angular_damping: kn_units::NewtonMeterSecondsPerRadian::new(6.700_905_080_491_337),
        ..Compliance::default()
    };
    let chain = [
        (
            DVec3::new(-0.356_114_682_261_418_8, -0.924_632_325_967_968_7, -0.135_045_899_059_959_48),
            Shape::Capsule {
                half_length: Meters::new(0.412_784_881_045_560_2),
                radius: Meters::new(0.075_859_459_336_950_29),
            },
            0.040_061_288_163_496_17,
            None,
        ),
        (
            DVec3::new(0.513_700_850_024_782_2, -0.174_222_029_071_869_9, -0.840_094_114_531_161_7),
            Shape::Box {
                half_extents: DVec3::new(
                    0.002_885_383_224_157_960_5,
                    0.003_493_889_981_474_421,
                    0.003_288_145_685_654_592_7,
                ),
            },
            0.002_802_928_011_468_707_6,
            Some(JointKind::Fixed),
        ),
        (
            DVec3::new(-0.333_998_654_357_522_8, -0.932_533_532_536_283_9, 0.137_208_270_824_916_27),
            Shape::Box {
                half_extents: DVec3::new(0.014_859_304_087_677_066, 0.154_126_510_606_754_2, 0.004_248_702_504_241_605),
            },
            0.166_387_992_440_745_54,
            Some(JointKind::Ball),
        ),
    ];
    let steps = [(1.0 / 240.0, 1), (1.0 / 60.0, 4)];
    for (step, substeps) in steps {
        let settings = Settings { step: kn_units::Seconds::new(step), substeps, ..Settings::default() };
        let mut w = World::new(settings);
        let ground = Pose::at(DVec3::new(0.0, -0.5, 0.0));
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(100.0, 0.5, 100.0)), Material::CONCRETE, ground)).unwrap();
        let (mut prev, mut at, mut links) =
            (None, DVec3::new(-0.115_115_237_615_880_63, 1.636_431_265_948_940_6, 1.393_675_537_331_093_6), Vec::new());
        for (dir, shape, kg, kind) in chain {
            // A link's length along its own x axis, as the fuzzer laid it.
            let len = 2.0 * shape.local_half_extents().x;
            let density = kn_units::KilogramsPerCubicMeter::new(kg / shape.volume().value());
            let pose = Pose::new(at + dir * (len / 2.0), DQuat::from_rotation_arc(DVec3::X, dir));
            let link = w.add_body(&BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, pose)).unwrap();
            if let (Some(p), Some(kind)) = (prev, kind) {
                let joint = joint_here(&w, kind, p, link, at, dir);
                let joint = if kind == JointKind::Ball { joint.with_compliance(spring) } else { joint };
                w.add_joint(p, link, &joint).unwrap();
            }
            links.push((link, kg));
            (prev, at) = (Some(link), at + dir * len);
        }
        let g = w.settings().g().value();
        let energy = |w: &World| {
            let height: f64 = links.iter().map(|&(b, kg)| kg * g * w.pose(b).unwrap().position.y).sum();
            w.kinetic_energy().value() + height
        };
        let start = energy(&w);
        for n in 0..40 {
            w.step();
            let gained = energy(&w) - start;
            assert!(gained < 1e-3, "{substeps} substep(s) of {step:.4} s, step {n}: gained {gained:.3e} J");
        }
    }
}
