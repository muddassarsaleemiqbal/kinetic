//! PER-02 (c) in the world: a push the person cannot step out of, a braced fall, and lying still.

use kn_math::{DQuat, DVec3};
use kn_person_balance::fall::{Stage, State};
use kn_person_body::{Build, Joint, Layout, Segment};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{Kilograms, Meters, MetersPerSecond, Pascals};

use super::{stand, standing_with};
use crate::Person;

/// What came of a push under the fall machine.
#[derive(Debug)]
struct Fell {
    /// The machine's states in the order it took them, each with the time it was entered, s after the push.
    states: Vec<(State, f64)>,
    /// When a hand, and when the head, first touched the ground, s after the push.
    hand: Option<f64>,
    head: Option<f64>,
    /// Whether a blow to the head put them out.
    out: bool,
}

/// Pushes the standing person forward at the pelvis with `impulse` N·s and lets the fall machine and the balance
/// law hold them for `seconds`, in a world of `substeps` substeps.
fn push_and_watch(impulse: f64, seconds: f64, substeps: usize) -> Fell {
    let (mut world, mut person) = standing_with(DVec3::Y, Settings { substeps, ..Settings::default() });
    stand(&mut world, &mut person, 240);
    let pelvis = person.body(Segment::Pelvis).expect("pelvis");
    let at = world.pose(pelvis).expect("pose").position;
    let rate = 1.0 / world.settings().step.value();
    let posture = person.balance_posture(&world, DVec3::X);
    person.hold(&mut world, &posture);
    world.apply_force(pelvis, DVec3::X * impulse * rate, at);
    world.step();
    let mut fell = Fell { states: vec![(person.fall_state(), 0.0)], hand: None, head: None, out: false };
    let steps = (1_u32..).find(|n| f64::from(*n) >= seconds * rate).unwrap_or(1);
    for n in 1..=steps {
        let posture = person.balance_posture(&world, DVec3::X);
        person.hold(&mut world, &posture);
        world.step();
        let t = f64::from(n) / rate;
        fell.out |= person.is_out();
        let state = person.fall_state();
        if fell.states.last().is_none_or(|(s, _)| *s != state) {
            fell.states.push((state, t));
        }
        let touches = |s: Segment| {
            let mut v = Vec::new();
            world.touches(person.body(s).expect("segment"), &mut v);
            v.iter().any(|c| !(0..15).any(|i| Some(c.other) == Segment::ALL.get(i).and_then(|g| person.body(*g))))
        };
        if fell.hand.is_none() && (touches(Segment::HandLeft) || touches(Segment::HandRight)) {
            fell.hand = Some(t);
        }
        if fell.head.is_none() && touches(Segment::HeadNeck) {
            fell.head = Some(t);
        }
    }
    fell
}

/// When the machine first entered a state matching `f`.
fn entered(fell: &Fell, f: impl Fn(State) -> bool) -> Option<f64> {
    fell.states.iter().find(|(s, _)| f(*s)).map(|(_, t)| *t)
}

/// PER-02 (c), its first half: 200 N·s (Δv 2.5 m/s) knocks the person over (the trunk's Δv past §4.1's 2.2 m/s), the
/// fall is braced, the hands meet the ground before the head, and the body lies still within 3 s of the push.
#[test]
fn per02c_braced_fall_and_settling() {
    let fell = push_and_watch(200.0, 3.0, Settings::default().substeps);
    eprintln!("200 N·s: {fell:?}");
    let falling = entered(&fell, |s| s == State::Falling).expect("a fall");
    assert!(falling <= 0.01, "{falling}");
    let lying = entered(&fell, |s| matches!(s, State::Lying { .. })).expect("lying still");
    assert!(lying <= 3.0, "{lying}");
    let hand = fell.hand.expect("a hand down");
    assert!(fell.head.is_none_or(|head| hand <= head), "{fell:?}");
    assert!(!fell.out, "their arms and neck keep their head off the floor: {fell:?}");
}

/// Pushes the person steps out of, or takes on the ankles, never start a fall: 25 N·s, and 80 N·s at one substep and
/// at four.
#[test]
fn per02_no_fall_short_of_200() {
    for (impulse, substeps) in [(25.0, Settings::default().substeps), (80.0, 4), (80.0, 1)] {
        let fell = push_and_watch(impulse, 3.0, substeps);
        assert_eq!(fell.states.len(), 1, "{impulse} N·s: {fell:?}");
    }
}

/// PER-02 (c), the get-up's push-up: once the 200 N·s fall lies still, face down, the machine gets up, and the arms
/// push the body onto its hands and feet, the centre of mass past 0.40 of its standing height, within §4.4's push-up
/// time of 0.5–0.7 s and a twentieth of a second's grace, the trunk off the ground.
#[test]
fn per02c_push_up_onto_hands_and_feet() {
    let fell = push_and_watch(200.0, 4.0, Settings::default().substeps);
    eprintln!("200 N·s, getting up: {fell:?}");
    let pushing = entered(&fell, |s| s == State::GettingUp(Stage::PushUp)).expect("a push-up");
    let rising = entered(&fell, |s| s == State::GettingUp(Stage::Rise)).expect("on hands and feet");
    assert!(rising - pushing <= 0.75, "{fell:?}");
}

/// PER-02 (c), the whole get-up: standing again, physically, within 3.5 s of starting to get up (`docs/decisions.md`
/// §539).
#[test]
fn per02c_full_get_up() {
    let fell = push_and_watch(200.0, 7.0, Settings::default().substeps);
    let took = got_up(&fell);
    eprintln!("200 N·s: up in {took:?} s, {fell:?}");
    assert!(took.is_some_and(|t| t <= 3.5), "{fell:?}");
}

/// The same after harder and softer falls.
#[test]
fn per02c_gets_up_after_other_falls() {
    for impulse in [190.0, 215.0, 240.0] {
        let fell = push_and_watch(impulse, 7.0, Settings::default().substeps);
        let took = got_up(&fell);
        eprintln!("{impulse} N·s: up in {took:?} s");
        assert!(took.is_some_and(|t| t <= 3.5), "{impulse} N·s: {fell:?}");
    }
}

/// Pushed over backward, or forward and aside, facing any way, the person rolls over if they must and stands up at the
/// first try (`docs/decisions.md` §711). Of 120 such falls all end standing and one or two at the second try: of these six one may.
#[test]
fn gets_up_after_falls_all_ways() {
    let falls = [
        (0.0, -220.0, 0.0, 0.7),
        (0.0, -240.0, -60.0, 0.7),
        (2.4, -250.0, 30.0, 0.6),
        (-1.3, -280.0, 50.0, 0.8),
        (3.1, 230.0, 0.0, 0.7),
        (-0.6, 250.0, 40.0, 0.6),
    ];
    let mut again = 0;
    for (yaw, ahead, aside, friction) in falls {
        let turn = DQuat::from_rotation_y(yaw);
        let heading = turn * DVec3::X;
        let mut world = World::new(Settings::default());
        let at = Pose { position: DVec3::ZERO, rotation: turn };
        let mut person = Person::spawn(&mut world, Layout::standing(Build::REFERENCE), at, DVec3::Y, 1).expect("spawn");
        let sole =
            person.ankles(&world).expect("ankles").y - person.layout().joint(Joint::AnkleLeft).expect("ankle").anchor.y;
        let floor = Pose::at(DVec3::Y * (sole - 0.5));
        let ground = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
        // On a mat: the harder of these backward falls would knock them out on bare concrete.
        let mat = Material { friction, youngs_modulus: Pascals::new(5e6), ..Material::CONCRETE };
        world.add_body(&BodyDesc::fixed(ground, mat, floor)).expect("floor");
        let step = |person: &mut Person, world: &mut World| {
            let posture = person.balance_posture(world, heading);
            person.hold(world, &posture);
            world.step();
            person.fall_state()
        };
        for _ in 0..120 {
            step(&mut person, &mut world);
        }
        let pelvis = person.body(Segment::Pelvis).expect("pelvis");
        let at = world.pose(pelvis).expect("pose").position;
        world.apply_force(pelvis, turn * DVec3::new(ahead, 0.0, aside) * 240.0, at);
        let mut states = vec![step(&mut person, &mut world)];
        for k in 0..(12 * 240) {
            let state = step(&mut person, &mut world);
            if states.last() != Some(&state) {
                states.push(state);
            }
            if k >= 6 * 240 && state == State::Standing {
                break;
            }
        }
        eprintln!("{yaw} rad, ({ahead}, {aside}) N·s: {states:?}");
        assert_eq!(states.last(), Some(&State::Standing), "{yaw} {ahead} {aside}");
        again += usize::from(states.iter().filter(|s| matches!(s, State::Falling)).count() > 1);
        let first = states.iter().skip(2).take_while(|s| !matches!(s, State::Falling));
        let rolled = first.filter(|s| matches!(s, State::GettingUp(Stage::Roll))).count() > 0;
        assert_eq!(rolled, ahead < 0.0, "{yaw} {ahead} {aside}");
    }
    assert!(again <= 1, "{again} fell again");
}

/// How long after starting to get up the person stood, s: none if they never did, or fell again.
fn got_up(fell: &Fell) -> Option<f64> {
    let getting = entered(fell, |s| matches!(s, State::GettingUp(_)))?;
    let stood = fell.states.last().filter(|(s, t)| *s == State::Standing && *t > getting)?;
    Some(stood.1 - getting)
}

/// The trunk's facing is read right: pushed over forward the person lies face down, backward face up.
#[test]
fn a_fall_forward_lies_face_down_and_one_backward_face_up() {
    for (impulse, up) in [(200.0, false), (-200.0, true)] {
        let (mut world, mut person) = standing_with(DVec3::Y, Settings::default());
        stand(&mut world, &mut person, 240);
        let pelvis = person.body(Segment::Pelvis).expect("pelvis");
        let at = world.pose(pelvis).expect("pose").position;
        let rate = 1.0 / world.settings().step.value();
        world.apply_force(pelvis, DVec3::X * impulse * rate, at);
        for _ in 0..(5 * 240) {
            let posture = person.balance_posture(&world, DVec3::X);
            person.hold(&mut world, &posture);
            world.step();
            if matches!(person.fall_state(), State::Lying { .. }) {
                break;
            }
        }
        assert!(matches!(person.fall_state(), State::Lying { .. }), "{:?}", person.fall_state());
        let facing = person.facing_up(&world);
        assert!(if up { facing > 0.7 } else { facing < -0.7 }, "{impulse} N·s: {facing}");
    }
}

/// The deck under them gone as they are pushed over, the person falls on ground lower than they stood on and gets up
/// there (`docs/decisions.md` §955): how high they are is judged by the ground they lie on.
#[test]
fn gets_up_on_lower_ground() {
    for (drop, ahead) in [(0.3, 230.0), (0.5, 250.0), (0.6, 220.0), (0.4, -230.0), (0.25, -250.0), (0.5, -215.0)] {
        let mut world = World::new(Settings::default());
        let at = Pose::at(DVec3::ZERO);
        let mut person = Person::spawn(&mut world, Layout::standing(Build::REFERENCE), at, DVec3::Y, 1).expect("spawn");
        let sole =
            person.ankles(&world).expect("ankles").y - person.layout().joint(Joint::AnkleLeft).expect("ankle").anchor.y;
        // On a mat, so that no blow to the head keeps them down.
        let material = Material { friction: 0.7, youngs_modulus: Pascals::new(5e6), ..Material::CONCRETE };
        let deck = Shape::cuboid(DVec3::new(20.0, 0.2, 20.0));
        let deck = world.add_body(&BodyDesc::fixed(deck, material, Pose::at(DVec3::Y * (sole - 0.1)))).expect("deck");
        let floor = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
        let floor_at = Pose::at(DVec3::Y * (sole - drop - 0.5));
        world.add_body(&BodyDesc::fixed(floor, material, floor_at)).expect("floor");
        let step = |person: &mut Person, world: &mut World| {
            let posture = person.balance_posture(world, DVec3::X);
            person.hold(world, &posture);
            world.step();
            person.fall_state()
        };
        for _ in 0..120 {
            step(&mut person, &mut world);
        }
        let pelvis = person.body(Segment::Pelvis).expect("pelvis");
        let on = world.pose(pelvis).expect("pose").position;
        world.apply_force(pelvis, DVec3::X * ahead * 240.0, on);
        let mut states = vec![step(&mut person, &mut world)];
        for n in 0..(8 * 240) {
            if n == 60 {
                assert!(world.remove_body(deck));
            }
            let state = step(&mut person, &mut world);
            if states.last() != Some(&state) {
                states.push(state);
            }
        }
        let (c, _) = person.centre_of_mass(&world);
        eprintln!("{drop} m down, {ahead} N·s: {states:?}, centre {:.2} m over the floor", c.y - sole + drop);
        assert!(states.contains(&State::Falling), "{drop} {ahead}");
        assert_eq!(states.last(), Some(&State::Standing), "{drop} {ahead}: {states:?}");
        assert!(c.y - sole + drop > 0.85, "{drop} {ahead}");
    }
}

/// Pushed over on slopes of 6 to 16 %, any way across them, most stand again for a second within 14 (`docs/decisions.md`
/// §1308).
#[test]
fn most_get_up_on_a_slope() {
    let falls = (0_u32..12).map(|k| (f64::from(k % 3) * 0.05 + 0.06, f64::from(k) * 2.4, f64::from(k) * 1.1));
    let up = falls.filter(|&(grade, uphill, push)| {
        let rises = DVec3::new(kn_math::det::cos(uphill), 0.0, kn_math::det::sin(uphill)) * grade;
        let (mut world, mut person) = standing_with(DVec3::Y - rises, Settings::default());
        let ankles = person.ankles(&world).expect("ankles");
        let foot = ankles.y - rises.dot(ankles) - person.layout().joint(Joint::AnkleLeft).expect("ankle").anchor.y;
        let ground = |x: f64, z: f64| foot + rises.dot(DVec3::new(x, 0.0, z));
        stand(&mut world, &mut person, 240);
        let pelvis = person.body(Segment::Pelvis).expect("pelvis");
        let at = world.pose(pelvis).expect("pose").position;
        let push = DVec3::new(kn_math::det::cos(push), 0.0, kn_math::det::sin(push)) * 215.0;
        world.apply_force(pelvis, push * 240.0, at);
        let (mut stood, mut down) = (0, false);
        for _ in 0..(14 * 240) {
            let posture = person.walking_posture(&world, DVec3::X, MetersPerSecond::new(0.0), &ground);
            person.hold(&mut world, &posture);
            world.step();
            stood = if person.fall_state() == State::Standing { stood + 1 } else { 0 };
            down |= person.fall_state() == State::Falling;
            if down && stood == 240 {
                return true;
            }
        }
        eprintln!("{grade:.2} up {uphill:.1}, pushed {push:.0}: {:?}", person.fall_state());
        false
    });
    let up = up.count();
    assert!(up >= 9, "{up} of 12");
}

/// Light and heavy, short and tall, pushed over on the level, most stand again for a second within 10: each has the strength of
/// their own mass (`docs/decisions.md` §1309).
#[test]
fn people_of_other_builds_get_up() {
    let builds = [(1.55, 52.0), (1.6, 58.0), (1.75, 55.0), (1.85, 100.0)];
    let falls = builds.iter().flat_map(|b| [0.4, 2.6, 4.9].map(|way| (*b, way)));
    let up = falls.filter(|&((tall, heavy), way)| {
        let build = Build::new(Meters::new(tall), Kilograms::new(heavy)).expect("a build");
        let mut world = World::new(Settings::default());
        let at = Pose::at(DVec3::ZERO);
        let mut person = Person::spawn(&mut world, Layout::standing(build), at, DVec3::Y, 1).expect("spawn");
        let ankle = person.layout().joint(Joint::AnkleLeft).expect("ankle").anchor.y;
        let floor = person.ankles(&world).expect("ankles").y - ankle;
        let ground = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
        let below = Pose::at(DVec3::Y * (floor - 0.5));
        world.add_body(&BodyDesc::fixed(ground, Material::CONCRETE, below)).expect("floor");
        stand(&mut world, &mut person, 240);
        // 2.5 m/s of it, over 0.3 s, at the chest.
        let push = DVec3::new(kn_math::det::cos(way), 0.0, kn_math::det::sin(way)) * (2.5 / 0.3 * heavy);
        let chest = person.body(Segment::Torso).expect("a chest");
        let (mut stood, mut down) = (0, false);
        for step in 0..(10 * 240) {
            if step < 72 {
                let at = world.pose(chest).expect("pose").position;
                world.apply_force(chest, push, at);
            }
            let posture = person.walking_posture(&world, DVec3::X, MetersPerSecond::new(0.0), &|_: f64, _: f64| floor);
            person.hold(&mut world, &posture);
            world.step();
            stood = if person.fall_state() == State::Standing { stood + 1 } else { 0 };
            down |= person.fall_state() == State::Falling;
            if down && stood == 240 {
                return true;
            }
        }
        eprintln!("{tall} m, {heavy} kg, pushed {way}: {:?}", person.fall_state());
        false
    });
    let up = up.count();
    assert!(up >= 10, "{up} of 12");
}
