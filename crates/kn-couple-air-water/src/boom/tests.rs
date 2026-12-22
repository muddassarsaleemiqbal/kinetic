//! A boom of members in the wind, against the code's load by hand.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, Compliance, JointDesc, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, NewtonSecondsPerMeter, NewtonsPerMeter, PascalSeconds};

use super::{Cut, LatticeBoom, Member};

const AIR: (KilogramsPerCubicMeter, PascalSeconds) = (KilogramsPerCubicMeter::new(1.225), PascalSeconds::new(1.789e-5));
const SIDE: f64 = 1.5;
const BAY: f64 = 2.0;
/// The angle bars' breadth, chords and lacing.
const BAR: (f64, f64) = (0.1, 0.06);

fn corner(x: f64, k: u32) -> DVec3 {
    let h = 0.5 * SIDE;
    let (y, z) = [(-h, -h), (h, -h), (h, h), (-h, h)][usize::try_from(k % 4).unwrap()];
    DVec3::new(x, y, z)
}

/// The members of a boom along x of `bays` bays, 2 m each: 4 chords and in each face of each bay a batten and a
/// diagonal, each member's ends handed to `body` for the body that carries it.
fn members(bays: u32, body: &mut dyn FnMut(DVec3, DVec3, f64) -> (BodyId, Pose)) -> Vec<Member> {
    let mut out = Vec::new();
    let mut add = |a: DVec3, b: DVec3, breadth: f64| {
        let (body, pose) = body(a, b, breadth);
        let ends = [a, b].map(|p| pose.inverse().transform_point(p));
        out.push(Member { body, ends, breadth: Meters::new(breadth), round: false });
    };
    for bay in 0..bays {
        let x = BAY * f64::from(bay);
        for k in 0..4 {
            add(corner(x, k), corner(x + BAY, k), BAR.0);
            add(corner(x + 0.5 * BAY, k), corner(x + 0.5 * BAY, k + 1), BAR.1);
            add(corner(x, k), corner(x + BAY, k + 1), BAR.1);
        }
    }
    out
}

/// A world with each member a body of its own, moving at `velocity`.
fn loose(bays: u32, velocity: DVec3) -> (World, Vec<Member>) {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let made = members(bays, &mut |a, b, breadth| {
        let along = b - a;
        let turn = DQuat::from_rotation_arc(DVec3::X, along.normalize());
        let shape = Shape::cuboid(DVec3::new(along.length(), breadth, breadth));
        let pose = Pose::new((a + b) * 0.5, turn);
        let id = world.add_body(&BodyDesc { velocity, ..BodyDesc::dynamic(shape, Material::STEEL, pose) }).unwrap();
        world.set_group(id, 1);
        (id, pose)
    });
    (world, made)
}

/// The code's load on `bays` bays by hand: a face's steel is two chords, a batten and a 2.5 m diagonal a bay, on
/// `1.5 · 2` m² of face, so `φ` = 0.213 and `η` between 0.75 and 0.59; `F = q A 1.7 (1 + η)`.
fn hand(bays: f64, speed: f64) -> f64 {
    let area = 2.0 * BAY * BAR.0 + (SIDE + 2.5) * BAR.1;
    let phi = area / (SIDE * BAY);
    let eta = 0.75 + (0.59 - 0.75) * (phi - 0.2) / 0.1;
    0.5 * 1.225 * speed * speed * area * bays * 1.7 * (1.0 + eta)
}

const CUT: Cut = Cut { axis: DVec3::X, face: DVec3::Y, lengths: 5 };

/// A steady wind across a 40 m boom loads it as the code does, whether its members are bodies of their own or one body
/// carries them all, and its load is spread along it: the moment about its foot is the load at its middle.
#[test]
fn boom_takes_the_codes_load_along_its_length() {
    let wind = DVec3::Y * 20.0;
    let (mut world, parts) = loose(20, DVec3::ZERO);
    let boom = LatticeBoom::new(&world, &parts, &CUT).unwrap();
    assert_eq!(boom.lengths(), 5);
    let load = boom.load(&mut world, &|_| wind, AIR);
    let want = hand(20.0, 20.0);
    assert!((load.force - DVec3::Y * want).length() < 1e-9 * want, "{load:?} against {want}");
    assert!((load.moment.z - 20.0 * want).abs() < 1e-6 * 20.0 * want, "{load:?}");

    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::new(40.0, 0.5, 0.5));
    let pose = Pose::new(DVec3::X * 20.0, DQuat::IDENTITY);
    let one = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose)).unwrap();
    let parts = members(20, &mut |_, _, _| (one, pose));
    let boom = LatticeBoom::new(&world, &parts, &CUT).unwrap();
    let whole = boom.load(&mut world, &|_| wind, AIR);
    assert!((whole.force - load.force).length() < 1e-9 * want, "{whole:?}");
}

/// The windward face takes the larger part, the leeward its `η` of it: chords on the windward side are pushed
/// `1 / η` as hard as those behind them, and their speeds after a step say so.
#[test]
fn windward_face_shields_the_leeward() {
    let (mut world, parts) = loose(10, DVec3::ZERO);
    let boom = LatticeBoom::new(&world, &parts, &CUT).unwrap();
    let _ = boom.load(&mut world, &|_| DVec3::Y * 20.0, AIR);
    world.step();
    // Bay 4's chords: corners 0 and 3 stand at −y, to windward, 1 and 2 behind.
    let speed = |k: usize| world.velocity(parts[4 * 12 + 3 * k].body).unwrap().0.y;
    let phi = (2.0 * BAY * BAR.0 + (SIDE + 2.5) * BAR.1) / (SIDE * BAY);
    let eta = 0.75 + (0.59 - 0.75) * (phi - 0.2) / 0.1;
    for (front, back) in [(0, 1), (3, 2)] {
        assert!(speed(front) > 0.0);
        assert!((speed(back) / speed(front) - eta).abs() < 1e-6, "{} against {eta}", speed(back) / speed(front));
    }
}

/// A gust over the outer half alone loads the outer lengths, and a boom swinging with the wind feels none.
#[test]
fn each_length_feels_the_wind_where_it_is() {
    let (mut world, parts) = loose(20, DVec3::ZERO);
    let boom = LatticeBoom::new(&world, &parts, &Cut { lengths: 4, ..CUT }).unwrap();
    let gust = |p: DVec3| if p.x > 20.0 { DVec3::Y * 20.0 } else { DVec3::ZERO };
    let load = boom.load(&mut world, &gust, AIR);
    let want = hand(10.0, 20.0);
    assert!((load.force.y - want).abs() < 1e-9 * want, "{load:?} against {want}");
    let (mut world, parts) = loose(20, DVec3::Y * 20.0);
    let boom = LatticeBoom::new(&world, &parts, &CUT).unwrap();
    let with = boom.load(&mut world, &|_| DVec3::Y * 20.0, AIR);
    assert!(with.force.length() < 1e-9 * want, "{with:?}");
}

/// The boom, one body on a sprung slide, in a 15 m/s side wind comes to stand where its spring holds the code's load.
#[test]
fn sprung_boom_stands_where_the_wind_holds_it() {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let foot = Pose::new(DVec3::NEG_Y * 5.0, DQuat::IDENTITY);
    let post = world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::ONE), Material::STEEL, foot)).unwrap();
    let pose = Pose::new(DVec3::X * 10.0, DQuat::IDENTITY);
    let shape = Shape::cuboid(DVec3::new(20.0, 0.2, 0.2));
    let beam = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose)).unwrap();
    let mut slide = JointDesc::new(JointKind::Slider { limits: None }, DVec3::Y * 5.0, DVec3::NEG_X * 10.0, DVec3::Y);
    let stiffness = 2.0e5;
    slide.compliance = Compliance {
        linear_stiffness: NewtonsPerMeter::new(stiffness),
        linear_damping: NewtonSecondsPerMeter::new(4.0e4),
        ..Compliance::default()
    };
    let _ = world.add_joint(post, beam, &slide).unwrap();
    let parts = members(10, &mut |_, _, _| (beam, pose));
    let boom = LatticeBoom::new(&world, &parts, &CUT).unwrap();
    for _ in 0..(240 * 10) {
        let _ = boom.load(&mut world, &|_| DVec3::Y * 15.0, AIR);
        world.step();
    }
    let moved = world.pose(beam).unwrap().position.y;
    let want = hand(10.0, 15.0) / stiffness;
    assert!((moved / want - 1.0).abs() < 1e-3, "{moved} against {want}");
}

/// 20 mm of glaze on the same 40 m boom. A bay's bars are 8 m of chord 0.1 m across, 6 m of batten and 10 m of diagonal 0.06 m across, so its ice
/// weighs `900 π 0.02 (8 · 0.12 + 16 · 0.08)` = 126.7 kg, 2.53 t on the boom. Each face shows `4 · 0.14 + 4 · 0.1` = 0.96 m² a bay, φ = 0.32 and
/// η = 0.56, and takes 1.36 times the bare boom's wind.
#[test]
fn glaze_weighs_a_boom_down_and_catches_more_wind() {
    let (mut world, parts) = loose(20, DVec3::ZERO);
    let mut boom = LatticeBoom::new(&world, &parts, &CUT).unwrap();
    boom.glaze = Meters::new(0.02);
    let ice = 900.0 * core::f64::consts::PI * 0.02 * (8.0 * 0.12 + 16.0 * 0.08) * 20.0;
    assert!((boom.ice().value() / ice - 1.0).abs() < 1e-9, "{:?} against {ice}", boom.ice());
    let load = boom.load(&mut world, &|_| DVec3::Y * 20.0, AIR).force.y;
    let eta = 0.59 + (0.43 - 0.59) * (0.32 - 0.3) / 0.1;
    let want = 0.5 * 1.225 * 400.0 * 0.96 * 20.0 * 1.7 * (1.0 + eta);
    assert!((load / want - 1.0).abs() < 1e-9 && (load / hand(20.0, 20.0) - 1.36).abs() < 0.01, "{load} against {want}");
    let mut world = World::new(Settings::default());
    let shape = Shape::cuboid(DVec3::new(40.0, 0.5, 0.5));
    let pose = Pose::new(DVec3::X * 20.0, DQuat::IDENTITY);
    let one = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, pose)).unwrap();
    let parts = members(20, &mut |_, _, _| (one, pose));
    let mut boom = LatticeBoom::new(&world, &parts, &CUT).unwrap();
    boom.glaze = Meters::new(0.02);
    let hung = boom.load(&mut world, &|_| DVec3::ZERO, AIR).force;
    assert!((hung.y + ice * 9.80665).abs() < 1e-6 * ice, "{hung:?}");
}
