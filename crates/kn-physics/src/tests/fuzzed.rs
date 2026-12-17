//! Chains the fuzzer built that once threw themselves apart (#43), cut to the fewest links that still did.

use kn_math::{DQuat, DVec3};
use kn_units::{Meters, NewtonMeterSecondsPerRadian, NewtonMetersPerRadian, Radians, Seconds};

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

/// A joint's springs on its turning: stiffness (N·m/rad) and damping (N·m·s/rad).
fn sprung(stiffness: f64, damping: f64) -> Compliance {
    Compliance {
        angular_stiffness: NewtonMetersPerRadian::new(stiffness),
        angular_damping: NewtonMeterSecondsPerRadian::new(damping),
        ..Compliance::default()
    }
}

/// A link from its start, direction, shape, length (m) and mass (kg).
fn link(at: [f64; 3], dir: [f64; 3], shape: Shape, len: f64, kg: f64) -> Link {
    Link { at: DVec3::from_array(at), dir: DVec3::from_array(dir), shape, len, kg }
}

/// A capsule of this half length and radius (m).
fn capsule(half_length: f64, radius: f64) -> Shape {
    Shape::Capsule { half_length: Meters::new(half_length), radius: Meters::new(radius) }
}

/// A box of these half extents (m).
fn block(half_extents: [f64; 3]) -> Shape {
    Shape::Box { half_extents: DVec3::from_array(half_extents) }
}

/// A cylinder of this half length and radius (m).
fn cylinder(half_length: f64, radius: f64) -> Shape {
    Shape::Cylinder { half_length: Meters::new(half_length), radius: Meters::new(radius) }
}

/// Seed 100488's links 10 to 22, from a 0.09 kg rod 1.58 m long: a 0.8 g tab welded to its end, on a hinge on the tab
/// a 0.47 kg plate 1.48 m long lying a millimetre into the rod beside the hinge, and ten links hanging below it.
fn seed_100488() -> ([Link; 13], [(JointKind, Compliance); 12]) {
    (seed_100488_links(), seed_100488_joints())
}

/// Seed 100488's links 10 to 22 (`seed_100488`).
fn seed_100488_links() -> [Link; 13] {
    [
        link(
            [0.3232516470998876, 8.206643748245055, -0.16013521122757618],
            [-0.6629900523484941, -0.14900103662232073, -0.7336503810211066],
            capsule(0.7516627062023208, 0.03905806257894122),
            1.581441537562524,
            0.0895627421685117,
        ),
        link(
            [-0.7252283606747731, 7.971007319790642, -1.3203603978229266],
            [-0.7187654286458253, -0.6813500387711021, 0.13834154564049203],
            block([0.009777523879114899, 0.15628739794864155, 0.021980315849577374]),
            0.019555047758229797,
            0.0008024884816615353,
        ),
        link(
            [-0.7392838529589068, 7.957683487242401, -1.3176551222909794],
            [-0.5021736677406745, -0.8637385547692019, -0.04215823090558512],
            block([0.740050693269444, 0.018596367980527946, 0.0040419904531114065]),
            1.480101386538888,
            0.47267437352269637,
        ),
        link(
            [-1.482551794865198, 6.679262854721411, -1.3800535783083625],
            [0.365574894661784, 0.5197205635260018, 0.7721693675879928],
            block([0.02061422236711461, 0.02859912004615579, 0.003987341181039912]),
            0.04122844473422922,
            0.00037274758226647363,
        ),
        link(
            [-1.467479710524413, 6.700690125251985, -1.3482182362112962],
            [-0.5272863340379634, -0.037977198679732135, 0.848838532535632],
            cylinder(0.013497611722784644, 0.2016533649058384),
            0.02699522344556929,
            0.11499602887833625,
        ),
        link(
            [-1.481713922931563, 6.699664922287789, -1.3253036503562876],
            [-0.8030635955973123, -0.47011428234193847, 0.36617130275929677],
            capsule(0.006063570847115429, 0.004360839638011155),
            0.020848820970253167,
            1.278552972585892e-5,
        ),
        link(
            [-1.4984568520638992, 6.689863593779682, -1.3176694104206146],
            [-0.8627921681078801, 0.4132105716316678, 0.29128456557726107],
            capsule(0.0, 0.014627546061983925),
            0.02925509212396785,
            0.01839327088240515,
        ),
        link(
            [-1.5236979164257332, 6.701952107119364, -1.3091478536203618],
            [-0.2771712159089695, 0.20903084333513375, 0.9378071356127262],
            block([0.04111904148827775, 0.05334225402600285, 0.020152474015267513]),
            0.0822380829765555,
            0.002793572219182452,
        ),
        link(
            [-1.5464919458783677, 6.7191424029582185, -1.2320243925858365],
            [0.015856900955134545, -0.7270679587268183, 0.6863823585181346],
            block([0.45794657535004246, 0.007550435089985051, 0.026957732674266092]),
            0.9158931507000849,
            0.4890799338536511,
        ),
        link(
            [-1.5319687189022304, 6.053225839466833, -0.603371491657707],
            [-0.24399990906685579, -0.13400174529578215, -0.9604725798444486],
            capsule(0.20041109133018759, 0.025536948195831542),
            0.45189607905203827,
            0.005895431728415133,
        ),
        link(
            [-1.6422313210985964, 5.9926709761815395, -1.037405284526409],
            [0.6553107209508182, -0.3115553402209046, -0.6881141831024524],
            cylinder(0.30798423568421773, 0.13035966079807948),
            0.6159684713684355,
            0.23046909178453268,
        ),
        link(
            [-1.2385805780431736, 5.800762709518996, -1.4612619260189663],
            [0.17200365772840115, -0.8799968872957311, 0.44274170808483304],
            cylinder(0.021280561564430613, 0.003874531364559218),
            0.04256112312886123,
            5.2018185982496895e-5,
        ),
        link(
            [-1.2312599091879806, 5.763309053645788, -1.4424183416668854],
            [0.6563125115168623, -0.03175421609158899, -0.7538206397989093],
            cylinder(0.007271847098282316, 0.014769506947496996),
            0.014543694196564632,
            4.2302084445274445e-5,
        ),
    ]
}

/// The joints between seed 100488's links 10 to 22 (`seed_100488`): each one's kind and its springs on its turning.
fn seed_100488_joints() -> [(JointKind, Compliance); 12] {
    [
        (JointKind::Fixed, sprung(639044676.4410297, 10128.99895770758)),
        (
            JointKind::Hinge { limits: Some([Radians::new(0.0), Radians::new(1.779178155329927)]) },
            sprung(6.060514419102942, 0.0019884155608513756),
        ),
        (JointKind::Hinge { limits: Some([Radians::new(0.0), Radians::new(0.17009300866767976)]) }, sprung(0.0, 0.0)),
        (JointKind::Ball, sprung(0.0, 0.0)),
        (JointKind::Fixed, sprung(0.0, 0.0)),
        (JointKind::Ball, sprung(706820.3441259412, 32.21672489494492)),
        (
            JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(0.2725012876752118)]) },
            sprung(4810080.172032885, 0.014196178724967496),
        ),
        (JointKind::Slider { limits: Some([Meters::new(0.0), Meters::new(0.27681342110471513)]) }, sprung(0.0, 0.0)),
        (JointKind::Fixed, sprung(15013.80259123584, 944423.8665138285)),
        (
            JointKind::Hinge { limits: Some([Radians::new(0.0), Radians::new(1.3268469090719628)]) },
            sprung(29601163.888336398, 9749.164456524131),
        ),
        (JointKind::Ball, sprung(238503.46642009233, 48838.16466993763)),
        (JointKind::Fixed, sprung(0.0, 0.0)),
    ]
}

/// Seed 100488's chain at rest 8 m up, at 60 Hz in four substeps: a plate hinged on a tab welded to a rod's end, lying
/// a millimetre into the rod beside the hinge. Nothing gives the chain energy, so it never holds more than it started
/// with (to rounding, 1e-9 of it). The tab and the rod are one rigid body, so the hinge joins the plate to the rod as
/// it joins it to the tab, and they do not collide. Their contact was blocked along its normal by the hinge: its mass
/// was 3e10 kg, and its push-out spun the chain's links to 2e4 rad/s in its first step (#43).
#[test]
fn a_plate_hinged_on_a_weld_beside_a_rod_does_not_collide_with_the_rod() {
    let (links, joints) = seed_100488();
    let mut world = World::new(Settings { step: Seconds::new(1.0 / 60.0), substeps: 4, ..Settings::default() });
    let ground = Pose::at(DVec3::new(0.0, -0.5, 0.0));
    world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(200.0, 1.0, 200.0)), Material::CONCRETE, ground)).unwrap();
    let bodies = built(&mut world, &links, &joints);
    let e0 = energy(&world, &bodies);
    let mut gained = f64::NEG_INFINITY;
    for _ in 0..30 {
        world.step();
        gained = gained.max(energy(&world, &bodies) - e0);
    }
    println!("plate: gained {gained:.3e} J of {e0:.3e} J, {} faults", world.faults());
    assert_eq!(world.faults(), 0);
    assert!(gained <= 1e-9 * e0, "gained {gained:.3e} J of {e0:.3e} J");
}

/// Seed 100584's links 4 to 7: a 0.76 kg drum, on a hinge at its lower stop a 0.55 kg disc 6.5 mm thick, on a hinge
/// at its lower stop a 13 g pin, and a 14 mg tab welded to the pin's end. The pin lies 0.85 mm into the drum beside
/// both hinges, as the fuzzer built it (it builds, as the stress scenes are checked, to 1 mm).
fn seed_100584() -> ([Link; 4], [(JointKind, Compliance); 3]) {
    let links = [
        link(
            [-0.06302830480527104, 1.4181872748576083, -0.20965142490725033],
            [-0.6122286944020889, -0.7485488955103575, -0.25465776403034984],
            cylinder(0.11079153982784015, 0.11620547348903626),
            0.2215830796556803,
            0.7642636866794732,
        ),
        link(
            [-0.19868782436446225, 1.2523215053175654, -0.2660792765193248],
            [-0.7841322279188443, -0.17306724686874325, 0.5959734702151624],
            cylinder(0.0032529760168581987, 0.11697955401649868),
            0.0065059520337163975,
            0.5505322175966296,
        ),
        link(
            [-0.20378935102739343, 1.25119553811083, -0.2622019017087374],
            [-0.34899750644410077, -0.7709579032192235, -0.5327519610096413],
            cylinder(0.044320049208563715, 0.010181321669091211),
            0.08864009841712743,
            0.013002602552436703,
        ),
        link(
            [-0.23472452434593058, 1.1828577536940157, -0.30942508796454965],
            [-0.6711585012790425, -0.5896815478398465, -0.4492459663681712],
            block([0.0036657784236944955, 0.0033204541635127325, 0.21506205607618697]),
            0.007331556847388991,
            0.013563460920988275,
        ),
    ];
    let hinge = |upper: f64| JointKind::Hinge { limits: Some([Radians::new(0.0), Radians::new(upper)]) };
    let joints = [
        (hinge(0.7077200208929544), Compliance::default()),
        (hinge(1.7094727136571137), Compliance::default()),
        (JointKind::Fixed, Compliance::default()),
    ];
    (links, joints)
}

/// Seed 100584's chain (`seed_100584`) falling free above the ground at 240 Hz in one substep: nothing gives it energy,
/// so it never holds more than it started with (to rounding, 1e-9 of it). Its pin starts 0.85 mm into its drum, as
/// built, and stays there: parts of one machine may sit up to 1 mm in each other. Pushed out between the stops of the
/// hinges that join them, the contact and the stops fought (the contact's mass swung between 7e4 and 1e3 kg, the stops
/// were passed by 0.1 rad), and the chain gained 2.7 J of its 17 J in a quarter of a second (#43).
#[test]
fn a_pin_built_into_its_drum_between_two_stopped_hinges_gains_no_energy() {
    let (links, joints) = seed_100584();
    let mut world = World::new(Settings { step: Seconds::new(1.0 / 240.0), substeps: 1, ..Settings::default() });
    let ground = Pose::at(DVec3::new(0.0, -0.5, 0.0));
    world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(200.0, 1.0, 200.0)), Material::CONCRETE, ground)).unwrap();
    let bodies = built(&mut world, &links, &joints);
    let e0 = energy(&world, &bodies);
    let mut gained = f64::NEG_INFINITY;
    for _ in 0..60 {
        world.step();
        gained = gained.max(energy(&world, &bodies) - e0);
    }
    println!("drum: gained {gained:.3e} J of {e0:.3e} J, {} faults", world.faults());
    assert_eq!(world.faults(), 0);
    assert!(gained <= 1e-9 * e0, "gained {gained:.3e} J of {e0:.3e} J");
}

/// Seed 100756's link 3 alone: a 47 mg steel rod, 0.39 m long and 6.2 mm across, falling from 6.1 m nearly flat at
/// 13 m/s with its sideways speed square to its axis, at 60 Hz in four substeps. It lands rolling at its own axis at
/// v/r, 2,700 rad/s, and wobbles. Euler's equations then swing its spin with its axis by a radian a substep, while
/// the contact rows read it at the substep's start arms: the solve took the rod's end as moving at 200 m/s and drove
/// it there. It rose spinning at 2,400 rad/s with 1,700 times its energy (#43). The contacts take energy and give
/// none, so it never holds more than it started with (to rounding, 1e-9 of it).
#[test]
fn a_thin_rod_landing_across_its_axis_with_friction_gains_no_energy() {
    let mut world = World::new(Settings { step: Seconds::new(1.0 / 60.0), substeps: 4, ..Settings::default() });
    let ground = Pose::at(DVec3::new(0.0, -0.5, 0.0));
    world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(200.0, 1.0, 200.0)), Material::CONCRETE, ground)).unwrap();
    let shape = capsule(0.196_613_860_235_183_62, 0.003_102_453_367_186_65);
    let density = kn_units::KilogramsPerCubicMeter::new(4.665_242_389_171_615e-5 / shape.volume().value());
    let rotation = DQuat::from_xyzw(
        5.830_860_551_195_734e-17,
        0.682_144_067_777_232_7,
        0.027_268_203_452_275_985,
        0.730_709_186_938_836_5,
    );
    let pose =
        Pose::new(DVec3::new(0.018_134_855_517_229_452, 6.098_434_721_868_698, -0.209_750_324_344_845_3), rotation);
    let rod = world.add_body(&BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, pose)).unwrap();
    // The fuzzer's velocity, its part along the axis taken out so that the rod lands rolling.
    let (v, axis) =
        (DVec3::new(9.171_322_492_952_063, -1.095_132_591_840_051_4, -9.509_639_170_203_414), rotation * DVec3::X);
    let level = DVec3::new(v.x, 0.0, v.z);
    world.teleport(rod, pose, v - axis * axis.dot(level), DVec3::ZERO).unwrap();
    let e0 = energy(&world, &[rod]);
    let mut most = f64::NEG_INFINITY;
    for _ in 0..70 {
        world.step();
        most = most.max(energy(&world, &[rod]) - e0);
    }
    println!("thin rod: gained {most:.3e} J of {e0:.3e} J, {} faults", world.faults());
    assert_eq!(world.faults(), 0);
    assert!(most <= 1e-9 * e0, "gained {most:.3e} J of {e0:.3e} J");
}
