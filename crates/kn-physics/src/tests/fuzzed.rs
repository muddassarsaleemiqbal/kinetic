//! Chains the fuzzer built that once threw themselves apart (#43), cut to the fewest links that still did.

use kn_math::{DQuat, DVec3};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, Seconds};

use crate::{BodyDesc, BodyId, Compliance, JointDesc, JointKind, Material, Pose, Settings, Shape, World};

/// A link as the fuzzer laid it: its start, the direction it runs, its shape, its length (m) and its mass (kg).
struct Link {
    at: DVec3,
    dir: DVec3,
    shape: Shape,
    len: f64,
    kg: f64,
}

/// The links built free, each joined to the one before at its start by `joints`' kind and compliance, the joint's
/// frame along the later link (as the fuzzer joins them).
fn built(world: &mut World, links: &[Link], joints: &[(JointKind, Compliance)]) -> Vec<BodyId> {
    let mut bodies: Vec<BodyId> = Vec::new();
    for (i, l) in links.iter().enumerate() {
        let density = kn_units::KilogramsPerCubicMeter::new(l.kg / l.shape.volume().value());
        let pose = Pose::new(l.at + l.dir * (l.len / 2.0), DQuat::from_rotation_arc(DVec3::X, l.dir));
        let b = world.add_body(&BodyDesc::dynamic(l.shape, Material { density, ..Material::STEEL }, pose)).unwrap();
        if let (Some(&p), Some(&(kind, compliance))) = (bodies.last(), i.checked_sub(1).and_then(|j| joints.get(j))) {
            let (pp, pc) = (world.pose(p).unwrap(), world.pose(b).unwrap());
            let frame = DQuat::from_rotation_arc(DVec3::X, l.dir);
            let mut d = JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, DVec3::X);
            d.anchor_parent = pp.inverse().transform_point(l.at);
            d.frame_parent = pp.rotation.inverse() * frame;
            d.anchor_child = pc.inverse().transform_point(l.at);
            d.frame_child = pc.rotation.inverse() * frame;
            d.compliance = compliance;
            world.add_joint(p, b, &d).unwrap();
        }
        bodies.push(b);
    }
    bodies
}

/// Total energy (kinetic and gravity's) of `bodies`, J.
fn energy(world: &World, bodies: &[BodyId]) -> f64 {
    let g = 9.806_65;
    bodies
        .iter()
        .map(|&b| {
            let m = crate::MassProperties::of(&world.shape(b).unwrap(), &world.material(b).unwrap()).mass.value();
            m * g * world.pose(b).unwrap().position.y
        })
        .sum::<f64>()
        + world.kinetic_energy().value()
}

/// Seed 100136's links 3 to 5: an 86 g plate, on a ball sprung at 4.1e8 N·m/rad a 0.25 g pin, and on a slider at its
/// stop a 32 mg disc, falling from 10 m in no one's way.
fn seed_100136() -> ([Link; 3], [(JointKind, Compliance); 2]) {
    let v = DVec3::new;
    let links = [
        Link {
            at: v(-0.07495888523561826, 10.498371472010863, 0.027819580274641594),
            dir: v(-0.6228740032329456, -0.10008751798487196, 0.7758933334165156),
            shape: Shape::Box { half_extents: v(0.25253883513534686, 0.04694498078672503, 0.012335692662664283) },
            len: 0.5050776702706937,
            kg: 0.08636674776976326,
        },
        Link {
            at: v(-0.389558635660695, 10.447819501603888, 0.4197059774952179),
            dir: v(0.8312808740111981, -0.3324737678780181, 0.44545853025413296),
            shape: Shape::Capsule {
                half_length: Meters::new(0.022990544607801533),
                radius: Meters::new(0.0034168263601735928),
            },
            len: 0.05281474193595025,
            kg: 0.00025232694071733707,
        },
        Link {
            at: v(-0.3456547508235024, 10.430259985352938, 0.44323275481375757),
            dir: v(0.9849562412073499, -0.12990408223848243, 0.11395671250288965),
            shape: Shape::Cylinder {
                half_length: Meters::new(0.00397478750293844),
                radius: Meters::new(0.005864901309868629),
            },
            len: 0.00794957500587688,
            kg: 3.242260561248912e-5,
        },
    ];
    let sprung = Compliance {
        angular_stiffness: NewtonMetersPerRadian::new(411_569_346.740_096),
        angular_damping: NewtonMeterSecondsPerRadian::new(17.885_233_185_751_833),
        ..Compliance::default()
    };
    let slider = JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(0.018_487_553_444_874_707)]) };
    (links, [(JointKind::Ball, sprung), (slider, Compliance::default())])
}

/// Seed 100136's links 7 and 8: a 6 g block and, on a free hinge along its own axis, a 0.33 kg rod 0.62 m long and
/// 3.3 cm across.
fn seed_100136_rod() -> [Link; 2] {
    let v = DVec3::new;
    [
        Link {
            at: v(-0.3042806059096634, 10.327084270859627, 0.3964877704236369),
            dir: v(-0.2900435317169209, -0.628851327335167, 0.7214019391559564),
            shape: Shape::Box { half_extents: v(0.03881392990391004, 0.0115476773895358, 0.026192041824038545) },
            len: 0.07762785980782008,
            kg: 0.006107066072530926,
        },
        Link {
            at: v(-0.3267960645279495, 10.278267888181292, 0.4524886590215251),
            dir: v(0.8518200976330308, -0.5234392277150353, -0.020344438000135513),
            shape: Shape::Cylinder {
                half_length: Meters::new(0.3108069934112572),
                radius: Meters::new(0.016545814615409014),
            },
            len: 0.6216139868225145,
            kg: 0.3326744784201971,
        },
    ]
}

/// The links built as `built` does, flung at the fuzzer's 90 m/s at the ground 10 m below them at 60 Hz in four
/// substeps, and stepped `steps` steps: the most energy (kinetic and gravity's) they held above their start, the
/// energy they started with, and the faults.
fn flung(links: &[Link], joints: &[(JointKind, Compliance)], steps: usize) -> (f64, f64, u64) {
    let mut world = World::new(Settings { step: Seconds::new(1.0 / 60.0), substeps: 4, ..Settings::default() });
    let ground = Pose::at(DVec3::new(0.0, -0.5, 0.0));
    world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(200.0, 1.0, 200.0)), Material::CONCRETE, ground)).unwrap();
    let bodies = built(&mut world, links, joints);
    let at = DVec3::new(-61.616_003_409_909_98, -62.915_744_407_082_37, 18.767_231_928_171_24);
    for &b in &bodies {
        world.teleport(b, world.pose(b).unwrap(), at, DVec3::ZERO).unwrap();
    }
    let e0 = energy(&world, &bodies);
    let mut most = f64::NEG_INFINITY;
    for _ in 0..steps {
        world.step();
        most = most.max(energy(&world, &bodies) - e0);
    }
    (most, e0, world.faults())
}

/// A 0.25 g pin on a ball sprung at 4.1e8 N·m/rad, between an 86 g plate and a 32 mg disc on a slider at its stop,
/// flung at the ground: the contacts and joints take energy and give none, so it never holds more than it started
/// with (to rounding, 1e-9 of it). Its spin was pumped from 7e3 to 1e7 rad/s in four substeps after the landing, held
/// by momenta that left out its spring's armature, and the tree faulted 30 steps in (#43).
#[test]
fn a_light_pin_on_a_stiff_sprung_ball_flung_at_the_ground_gains_no_energy() {
    let (links, joints) = seed_100136();
    let (gained, e0, faults) = flung(&links, &joints, 60);
    println!("pin: gained {gained:.3e} J of {e0:.3e} J, {faults} faults");
    assert_eq!(faults, 0);
    assert!(gained <= 1e-9 * e0, "gained {gained:.3e} J of {e0:.3e} J");
}

/// A rod on a free hinge along its own axis under a 6 g block, flung at the ground, rolls off at 2,000 rad/s: a shaft
/// spinning on its own axis splits no step, so it turns 8 rad a substep. The contacts take energy and give none (to
/// rounding, 1e-9 of it). The first order of the turn that carries the solve's change of momentum through the free
/// motion's multiplied it by 8 each substep: it gained 100 J at a bounce 49 steps in and 1.6e5 J at the next (#43).
#[test]
fn a_rod_rolling_fast_on_its_own_axis_gains_no_energy_at_its_bounces() {
    let rod = seed_100136_rod();
    let (gained, e0, faults) = flung(&rod, &[(JointKind::Hinge { limits: None }, Compliance::default())], 130);
    println!("rod: gained {gained:.3e} J of {e0:.3e} J, {faults} faults");
    assert_eq!(faults, 0);
    assert!(gained <= 1e-9 * e0, "gained {gained:.3e} J of {e0:.3e} J");
}
