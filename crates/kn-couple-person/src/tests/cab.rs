//! PER-11 (a) whole: the person opens a cab's door by its handle, steps up into the cab, turns to face its front, steps
//! back to the seat and sits (`docs/decisions.md` §587).

use kn_math::{DQuat, DVec3};
use kn_person_body::skeleton::Side;
use kn_person_interact::reach::Grip;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_units::{MetersPerSecond, Radians};

use super::seat::{seat, sit};
use super::{stand, standing_on};
use crate::Person;

/// The cab's side, m ahead of where the person comes to stand by the door; the cab's front is toward +z.
const SIDE: f64 = 0.5;
/// The cab floor's height, m: a pickup's (PER-19's 0.38 m step-up).
const FLOOR: f64 = 0.38;
/// The door's width, m (PER-11 (a)), and its hinge line: at the front edge of the opening.
const WIDTH: f64 = 0.85;
const HINGE: DVec3 = DVec3::new(SIDE - 0.03, 1.0, 1.1);
/// The handle from the hinge, m.
const HANDLE: f64 = 0.75;
/// How far the hand draws the door before letting go of it, rad (40°), and the door's stop (70°).
const DRAWN: f64 = 0.7;
const STOP: f64 = 1.22;
/// The hand's pull at most, N (as PER-11 (b)'s).
const PULL: f64 = 150.0;
/// Where the person stands to step up through the open door, the middle of their ankles.
const BEFORE: DVec3 = DVec3::new(-0.45, 0.0, 0.6);
/// Where they stand in the cab before the seat, m past the cab's side.
const INSIDE: f64 = 0.65;
/// How far ahead of that they come to the seat, m: their calves clear its cushion.
const CLEAR: f64 = 0.15;

/// The door: a 25 kg panel hung at [`HINGE`], swinging out toward the person to its [`STOP`], the hinge rubbing a
/// little so the door stays where it comes to rest.
fn door(world: &mut World) -> BodyId {
    let material = Material { friction: 0.6, ..Material::STEEL };
    let post =
        world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), material, Pose::at(HINGE))).expect("post");
    let size = DVec3::new(0.04, 1.0, WIDTH);
    let light =
        Material { density: kn_units::KilogramsPerCubicMeter::new(25.0 / (size.x * size.y * size.z)), ..material };
    let centre = HINGE + DVec3::new(0.0, 0.0, -0.5 * WIDTH);
    let panel = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), light, Pose::at(centre))).expect("panel");
    world.set_group(panel, 1);
    world.set_group(post, 1);
    let limits = Some([Radians::new(0.0), Radians::new(STOP)]);
    let arm = DVec3::new(0.0, 0.0, 0.5 * WIDTH);
    world
        .add_joint(post, panel, &JointDesc::new(JointKind::Hinge { limits }, DVec3::ZERO, arm, DVec3::Y))
        .expect("hinge");
    panel
}

/// The door's opening, rad.
fn opening(world: &World, panel: BodyId) -> f64 {
    let across = world.pose(panel).expect("panel").rotation * DVec3::Z;
    across.x.atan2(across.z)
}

/// Draws the door open by its handle with the right hand and lets go of it, still swinging.
fn open(world: &mut World, person: &mut Person, panel: BodyId) {
    let step = |world: &mut World, person: &mut Person, a: f64| {
        let mut posture = person.standing_posture(world, DVec3::X);
        let point = HINGE + DQuat::from_rotation_y(a) * DVec3::new(0.0, 0.0, -HANDLE);
        let grip =
            Grip { point, hand: DQuat::from_rotation_y(-a) * DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2) };
        let _ = person.reach_posture(world, Side::Right, &grip, Radians::new(0.3), &mut posture);
        person.hold(world, &posture);
        world.step();
    };
    for _ in 0..240 {
        step(world, person, 0.0);
    }
    let handle = HINGE + DVec3::new(0.0, 0.0, -HANDLE);
    let grasp = person.grasp(world, Side::Right, panel, handle, [PULL; 3]).expect("grasp");
    for k in 0..360 {
        let s = f64::from(k) / 480.0;
        step(world, person, 1.5 * DRAWN * s * s * (3.0 - 2.0 * s));
    }
    grasp.release(world);
}

/// Steps the person to `place`, facing `heading`, until they stand there or `most` steps have gone by; the steps taken.
fn step_to(
    (world, person): (&mut World, &mut Person),
    (place, heading): (DVec3, DVec3),
    ground: &impl Fn(f64, f64) -> f64,
    most: u32,
) -> u32 {
    for k in 0..most {
        if person.stands_at(world, place, heading) {
            return k;
        }
        let posture = person.placing_posture(world, place, heading, ground);
        person.hold(world, &posture);
        world.step();
    }
    most
}

/// PER-11 (a): from standing beside the cab the person draws its door open, stands off clear of it, walks up onto the
/// cab's 0.38 m floor, turns to its front, steps back to the seat and sits, and seat, backrest and floor then carry the
/// weight, the seat 68–88 % of it: more of it stands on the feet the nearer the seat they come to stand. Measured: the door
/// drawn to 49° and swung on to its stop, 5.7 s to stand before it, 5.3 s up, 9.5 s round to the seat; 70.6 to 87.6 % on
/// the seat of twelve who set off at other times, all of whom got there (3 of 12 before `docs/decisions.md` §1302).
#[test]
fn per11a_into_the_cab() {
    for wait in [240, 282] {
        gets_into_the_cab(wait);
    }
}

/// One who sets off after `wait` steps.
fn gets_into_the_cab(wait: u32) {
    let (mut world, mut person) = standing_on(DVec3::Y);
    let cab = Material { friction: 0.7, ..Material::STEEL };
    let floor = DVec3::new(1.6, FLOOR, 2.4);
    let at = DVec3::new(SIDE + 0.5 * floor.x, 0.5 * FLOOR, BEFORE.z);
    world.add_body(&BodyDesc::fixed(Shape::cuboid(floor), cab, Pose::at(at))).expect("cab floor");
    let ground = |x: f64, z: f64| {
        if (at.x - x).abs() <= 0.5 * floor.x && (at.z - z).abs() <= 0.5 * floor.z { FLOOR } else { 0.0 }
    };
    let panel = door(&mut world);
    let place = DVec3::new(SIDE + INSIDE, FLOOR, BEFORE.z - 0.1);
    let seat = seat(&mut world, place, DVec3::Z);
    stand(&mut world, &mut person, wait);

    open(&mut world, &mut person, panel);
    let drawn = opening(&world, panel).to_degrees();
    // Off to where the opening is straight ahead and the door clear.
    let off = step_to((&mut world, &mut person), (BEFORE, DVec3::X), &ground, 2400);
    let swung = opening(&world, panel).to_degrees();
    // Up, and to a stop once the body is over the cab's floor.
    let mut up = 0;
    while person.centre_of_mass(&world).0.x < SIDE + 0.35 && up < 2400 {
        let posture = person.walking_posture(&world, DVec3::X, MetersPerSecond::new(0.6), &ground);
        person.hold(&mut world, &posture);
        world.step();
        up += 1;
    }
    // Across to the seat clear of its cushion, turned to the cab's front, and then back until it is behind the calves.
    let round = [place + DVec3::Z * CLEAR, place]
        .map(|at| step_to((&mut world, &mut person), (at, DVec3::Z), &ground, 3600))
        .iter()
        .sum::<u32>();
    eprintln!(
        "door drawn {drawn:.0}°, swung to {swung:.0}°; before it in {off} steps, up in {up}, at the seat in {round}"
    );
    assert!(swung > 60.0 && person.stands_at(&world, place, DVec3::Z), "{:?}", person.ankles(&world));
    // A moment to stand still in, as before any sitting down.
    for _ in 0..120 {
        let posture = person.placing_posture(&world, place, DVec3::Z, &ground);
        person.hold(&mut world, &posture);
        world.step();
    }
    sit(&mut world, &mut person, seat).check(0.68);
}
