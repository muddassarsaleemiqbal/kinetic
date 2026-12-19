//! PER-13 (b) in the world: pushing a rolling 1,500 kg pickup on concrete and on ice (`docs/decisions.md` §432).

use kn_math::{DQuat, DVec3};
use kn_person_body::skeleton::Side;
use kn_person_body::{Build, Layout, Segment};
use kn_person_interact::push::push;
use kn_person_interact::reach::Grip;
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, JointDesc, JointKind, MassProperties, Material, Pose, RowSide, Settings, Shape,
    World,
};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Newtons, Radians};

use super::stand;
use crate::Person;
use crate::hands::Press;

/// The pickup's mass, kg, and its tyres' rolling resistance coefficient on concrete (Wong, *Theory of Ground
/// Vehicles*, 4th ed., 2008, §1.2: about 0.013 for a car's tyres on concrete).
const MASS: f64 = 1500.0;
const ROLLING: f64 = 0.013;
/// The tailgate's face, along x, and the hands' height on it.
const TAILGATE: f64 = 0.45;
const HANDS: f64 = 1.0;
/// The boot's own friction (`crate::BOOT`): the pair's friction is the geometric mean with the floor's.
const BOOT: f64 = 0.7;

/// The person standing on a floor whose friction against the boot is `pair`, facing +x.
fn standing_on_floor(pair: f64) -> (World, Person) {
    let mut world = World::new(Settings::default());
    let layout = Layout::standing(Build::REFERENCE);
    let person = Person::spawn(&mut world, layout, Pose::at(DVec3::ZERO), DVec3::Y, 1).expect("spawn");
    let lift = person.layout().joint(kn_person_body::Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
    let top = person.ankles(&world).expect("ankles").y - lift;
    let material = Material { friction: pair * pair / BOOT, ..Material::CONCRETE };
    let floor = BodyDesc::fixed(Shape::cuboid(DVec3::new(20.0, 1.0, 20.0)), material, Pose::at(DVec3::Y * (top - 0.5)));
    world.add_body(&floor).expect("floor");
    (world, person)
}

/// The pickup: a body of [`MASS`] on a slider along +x from a fixed rail, held from rolling by a row that sticks up to
/// its rolling resistance, `C_rr m g`, and slips at it once pushed harder.
fn pickup(world: &mut World) -> BodyId {
    let size = DVec3::new(2.0, 1.0, 1.8);
    let centre = DVec3::new(TAILGATE + 0.5 * size.x, HANDS, 0.0);
    let material = Material { friction: 0.5, ..Material::STEEL };
    let inertia = |a: f64, b: f64| KilogramMetersSquared::new(MASS * (a * a + b * b) / 12.0);
    let mass = MassProperties {
        mass: Kilograms::new(MASS),
        inertia: [inertia(size.y, size.z), inertia(size.x, size.z), inertia(size.x, size.y)],
        volume: CubicMeters::new(size.x * size.y * size.z),
    };
    let rail = world
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), material, Pose::at(centre + DVec3::Y * 1.0)))
        .expect("rail");
    let truck = world
        .add_body(&BodyDesc::dynamic(Shape::cuboid(size), material, Pose::at(centre)).with_mass(mass))
        .expect("truck");
    world.set_group(truck, 1);
    world.set_group(rail, 1);
    let desc = JointDesc::new(JointKind::Slider { limits: None }, DVec3::NEG_Y * 1.0, DVec3::ZERO, DVec3::X);
    let joint = world.add_joint(rail, truck, &desc).expect("slider");
    let resistance = ROLLING * MASS * kn_person_balance::lipm::G;
    let kind = ExternalKind::Bounded { cap: resistance, slope: 0.0, rate: 0.0 };
    world.add_external_row(&[RowSide::Joint { joint, j: DVec3::X }], kind).expect("rolling");
    truck
}

/// What came of a push.
struct Pushed {
    /// The hands' push along +x, mean over the last 2 s, N.
    push: f64,
    /// The pickup's travel, m.
    rolled: f64,
    /// How far the feet slid, m.
    slid: f64,
    /// When the boots began to slide: the hands' push, the ground's push along the heading on the boots and its
    /// friction limit `μ N`, N.
    slipped_at: Option<(f64, f64, f64)>,
    /// The capture steps taken.
    steps: u32,
}

/// The feet's centres along x, and the ground's horizontal and vertical push on them.
fn feet(world: &World, person: &Person) -> (f64, f64, f64) {
    let mut touches = Vec::new();
    let (mut x, mut fx, mut fy) = (0.0, 0.0, 0.0);
    for foot in [Segment::FootLeft, Segment::FootRight] {
        let body = person.body(foot).expect("foot");
        x += 0.5 * world.pose(body).expect("pose").position.x;
        world.touches(body, &mut touches);
        fx += touches.iter().map(|t| t.force.x).sum::<f64>();
        fy += touches.iter().map(|t| t.force.y).sum::<f64>();
    }
    (x, fx, fy)
}

/// Stands 1 s on a floor of friction `pair`, reaches the tailgate 2 cm short with both hands for 1 s, puts the palms
/// to it (a push-only row each, capped at half `cap`) and drives them 5 cm into it over 1 s, then holds the push 3 s,
/// leaning into it ([`Person::brace`]).
fn push_truck(pair: f64, cap: f64) -> Pushed {
    let (mut world, mut person) = standing_on_floor(pair);
    stand(&mut world, &mut person, 240);
    let truck = pickup(&mut world);
    let start = world.pose(truck).expect("truck").position.x;
    let hand = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
    let point = |side: Side, depth: f64| {
        let z = if side == Side::Left { -0.2 } else { 0.2 };
        DVec3::new(TAILGATE + depth, HANDS, z)
    };
    let sides = [Side::Left, Side::Right];
    let mut presses: [Option<Press>; 2] = [None; 2];
    let ground = person.ankles(&world).expect("ankles").y
        - person.layout().joint(kn_person_body::Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y);
    let (x0, ..) = feet(&world, &person);
    let (mut sum, mut count, mut slipped_at) = (0.0, 0_u32, None);
    for k in 0..1440_u32 {
        let depth = match k {
            0..240 => -0.02,
            240..480 => -0.02 + 0.07 * f64::from(k - 240) / 240.0,
            _ => 0.05,
        };
        if k == 240 {
            for (slot, side) in presses.iter_mut().zip(sides) {
                let at = world.pose(truck).expect("truck").position.x - start;
                let face = point(side, at);
                *slot = Some(person.press(&mut world, side, truck, face, (DVec3::X, 0.5 * cap)).expect("press"));
            }
        }
        let mut posture = person.standing_posture(&world, DVec3::X);
        let rolled = world.pose(truck).expect("truck").position.x - start;
        for side in sides {
            // As deep into the tailgate as the arm reaches: the press's cap, not the reach, holds the palm at the face.
            for d in [depth, 0.03, 0.015, 0.0, -0.02] {
                let grip = Grip { point: point(side, rolled + d.min(depth)), hand };
                if person.reach_posture(&world, side, &grip, Radians::new(0.3), &mut posture).is_ok() {
                    break;
                }
            }
        }
        let asked = cap * (f64::from(k.saturating_sub(240)) / 240.0).min(1.0);
        posture.hands = person.brace(&world, DVec3::X, &presses, (ground, asked));
        person.hold(&mut world, &posture);
        world.step();
        let force: f64 = presses.iter().flatten().map(|p| p.force(&world)).sum();
        let (_, fx, fy) = feet(&world, &person);
        // The boots slide once both feet move back at more than 2 cm/s.
        let sliding = [Segment::FootLeft, Segment::FootRight]
            .iter()
            .all(|f| world.velocity(person.body(*f).expect("foot")).expect("velocity").0.x < -0.02);
        if slipped_at.is_none() && k > 240 && sliding {
            slipped_at = Some((force, fx, pair * fy));
        }
        if k >= 960 {
            sum += force;
            count += 1;
        }
    }
    let (x, ..) = feet(&world, &person);
    Pushed {
        push: sum / f64::from(count.max(1)),
        rolled: world.pose(truck).expect("truck").position.x - start,
        slid: (x - x0).abs(),
        slipped_at,
        steps: person.steps_taken(),
    }
}

/// PER-13 (b): on dry concrete (μ 0.80) the person pushes the 1,500 kg pickup with the muscles' sustained 250 N
/// (`kn-person-interact`'s push law), more than its 191 N rolling resistance, so it rolls, and the boots hold; on wet ice
/// (μ 0.10) asked the same, the boots slide before the push gets past `μ N`, 78 N for the 80 kg person, and the
/// pickup does not move.
#[test]
fn per13b_push_a_pickup() {
    let weight = Newtons::new(80.0 * kn_person_balance::lipm::G);
    let concrete = push(0.80, weight, 1.0);
    let dry = push_truck(0.80, concrete.sustained.value());
    eprintln!(
        "concrete: push {:.1} N, rolled {:.3} m, feet slid {:.1} mm, slipped {:?}, steps {}",
        dry.push,
        dry.rolled,
        dry.slid * 1e3,
        dry.slipped_at,
        dry.steps
    );
    let ice = push_truck(0.10, concrete.sustained.value());
    eprintln!(
        "ice: push {:.1} N, rolled {:.3} m, feet slid {:.1} mm, slipped at {:?}, steps {}",
        ice.push,
        ice.rolled,
        ice.slid * 1e3,
        ice.slipped_at,
        ice.steps
    );
    assert!(dry.push >= 0.99 * 250.0 && dry.rolled > 0.02 && dry.slid < 5e-3 && dry.steps == 0);
    // On ice the boots slide with the ground's push on them at its friction limit, the hands' push then no more than
    // that limit, 78 N for the 80 kg person: the body leaning in takes the rest.
    let (at, ground, limit) = ice.slipped_at.expect("the boots slide on ice");
    assert!((ground / limit - 1.0).abs() < 0.05 && at <= 1.05 * 78.45 && ice.push < 1.0, "{at} {ground} {limit}");
}
