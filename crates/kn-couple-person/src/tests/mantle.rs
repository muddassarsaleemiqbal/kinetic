//! PER-21 (a): out of a trench without a ladder (`docs/decisions.md` §957).

use kn_math::{DQuat, DVec3};
use kn_person_balance::fall::State;
use kn_person_body::{Build, Joint, Layout, Segment};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};
use kn_units::{Meters, Newtons, Pascals, Radians};

use crate::Person;
use crate::mantle::{Edge, HIGHEST, LOWEST, Refusal, edge_bears};

/// A trench's floor and one wall, a person standing before it.
struct Trench {
    world: World,
    person: Person,
    /// The ground above.
    bank: BodyId,
    edge: Edge,
}

/// A wall `deep` m high, its foot `before` m from the ankles of a person who faces it, turned by `yaw`.
fn trench(deep: f64, before: f64, yaw: f64) -> Trench {
    let turn = DQuat::from_rotation_y(yaw);
    let mut world = World::new(Settings::default());
    let at = Pose { position: DVec3::ZERO, rotation: turn };
    let person = Person::spawn(&mut world, Layout::standing(Build::REFERENCE), at, DVec3::Y, 1).expect("spawn");
    let ankles = person.ankles(&world).expect("ankles");
    let floor = ankles.y - person.layout().joint(Joint::AnkleLeft).expect("ankle").anchor.y;
    let material = Material { friction: 0.7, ..Material::CONCRETE };
    let ground = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
    world.add_body(&BodyDesc::fixed(ground, material, Pose::at(DVec3::Y * (floor - 0.5)))).expect("floor");
    let over = turn * DVec3::X;
    let edge = ankles.with_y(floor + deep) + over * before;
    let middle = Pose { position: edge + over * 4.0 - DVec3::Y * (0.5 * deep), rotation: turn };
    let bank = Shape::cuboid(DVec3::new(8.0, deep, 8.0));
    let bank = world.add_body(&BodyDesc::fixed(bank, material, middle)).expect("bank");
    let mut trench = Trench { world, person, bank, edge: Edge { at: edge, over, bears: None } };
    for _ in 0..60 {
        trench.step();
    }
    trench
}

impl Trench {
    fn step(&mut self) {
        let posture = self.person.balance_posture(&self.world, self.edge.over);
        self.person.hold(&mut self.world, &posture);
        self.world.step();
    }

    fn run(&mut self, seconds: u32) {
        for _ in 0..seconds * 240 {
            self.step();
        }
    }

    /// How far the centre of mass is past the edge and over it, m.
    fn out(&self) -> (f64, f64) {
        let c = self.person.centre_of_mass(&self.world).0 - self.edge.at;
        (c.dot(self.edge.over), c.y)
    }
}

/// Out of a 1.0 m trench, and any from [`LOWEST`] to [`HIGHEST`]: standing on the ground above within 14 s, wherever they
/// face, and from a little nearer or farther.
#[test]
fn per21a_climbs_out_of_a_trench() {
    for (deep, before, yaw) in [
        (1.0, 0.30, 0.0),
        (0.89, 0.30, 0.0),
        (0.93, 0.30, 2.3),
        (1.03, 0.30, -0.9),
        (0.97, 0.27, 0.0),
        (0.95, 0.33, 0.0),
    ] {
        let mut t = trench(deep, before, yaw);
        t.person.climb_over(&t.world, &t.edge).expect("they stand before it");
        assert!(t.person.is_climbing_over());
        t.run(14);
        let (past, over) = t.out();
        eprintln!(
            "{deep} m from {before} m at {yaw}: {:?}, {past:.2} m past the edge, {over:.2} m over it",
            t.person.fall_state()
        );
        assert!(!t.person.is_climbing_over() && t.person.fall_state() == State::Standing, "{deep}");
        assert!(past > 0.3 && over > 0.85, "{deep}: {past} {over}");
    }
}

/// From half a metre off, or nearer or farther by a hand's breadth, they step up to the wall first, and then climb. Of 96 such climbs
/// between 77 and 80 end on top, whichever way the solver rounds (§1387); of these six two may slip back.
#[test]
fn steps_up_to_the_wall_and_climbs() {
    let starts = [(0.98, 0.5), (0.9, 0.42), (0.92, 0.55), (0.95, 0.46), (1.0, 0.52), (0.94, 0.48)];
    let tops = starts.map(|(deep, off)| {
        let mut t = trench(deep, off, 0.0);
        assert_eq!(t.person.climb_over(&t.world, &t.edge), Err(Refusal::NotBefore));
        let place = t.person.climbing_place(&t.world, &t.edge);
        let level = t.edge.at.y - deep;
        let ground = move |_: f64, _: f64| level;
        for _ in 0..6 * 240 {
            if t.person.stands_at(&t.world, place, t.edge.over) && t.person.climb_over(&t.world, &t.edge).is_ok() {
                break;
            }
            let posture = t.person.placing_posture(&t.world, place, t.edge.over, &ground);
            t.person.hold(&mut t.world, &posture);
            t.world.step();
        }
        assert!(t.person.is_climbing_over());
        t.run(14);
        let (past, over) = t.out();
        eprintln!("{deep} m from {off} m: {:?}, {past:.2} m past the edge, {over:.2} m over it", t.person.fall_state());
        t.person.fall_state() == State::Standing && past > 0.3 && over > 0.85
    });
    assert!(tops.iter().filter(|top| **top).count() >= 4, "{tops:?}");
}

/// Out of a 2.0 m trench only by a ladder: refused, and the person goes on standing.
#[test]
fn per21a_refuses_a_deep_trench() {
    let mut t = trench(2.0, 0.30, 0.0);
    let Err(Refusal::TooHigh(by)) = t.person.climb_over(&t.world, &t.edge) else { panic!("climbed") };
    assert!((by.value() - (2.0 - HIGHEST.value())).abs() < 1e-3, "{by:?}");
    t.run(2);
    assert_eq!(t.person.fall_state(), State::Standing);
    let mut low = trench(0.6, 0.30, 0.0);
    let short = Meters::new(LOWEST.value() - 0.6);
    let Err(Refusal::TooLow(by)) = low.person.climb_over(&low.world, &low.edge) else { panic!("climbed") };
    assert!((by.value() - short.value()).abs() < 1e-3, "{by:?}");
}

/// An edge that breaks under the hands, or falls away as they hang on it, lets go of them cleanly: they come down in the
/// trench, and get up there.
#[test]
fn per21a_a_crumbling_edge_lets_go() {
    // The wall stands back by a metre once its edge has gone.
    for falls_away in [false, true] {
        let mut t = trench(1.0, 0.30, 0.0);
        if !falls_away {
            t.edge.bears = Some(Newtons::new(150.0));
        }
        t.person.climb_over(&t.world, &t.edge).expect("they stand before it");
        for n in 0..12 * 240 {
            if falls_away && n == 480 {
                let bank = t.world.pose(t.bank).expect("bank").position;
                assert!(t.world.remove_body(t.bank));
                let shape = Shape::cuboid(DVec3::new(8.0, 1.0, 8.0));
                let back = Pose::at(bank + DVec3::X);
                t.bank = t.world.add_body(&BodyDesc::fixed(shape, Material::CONCRETE, back)).expect("bank");
            }
            t.step();
            let fast = t.person.centre_of_mass(&t.world).1.length();
            assert!(fast < 5.0, "thrown at {fast} m/s");
        }
        let (past, over) = t.out();
        eprintln!("falls away {falls_away}: {:?} {past:.2} {over:.2}", t.person.fall_state());
        assert!(!t.person.is_climbing_over());
        assert!(past < 1.0 && over < 0.1, "{past} {over}");
        assert!(!t.person.is_out(), "they come down no harder than that");
    }
}

/// Damp sand breaks under a hand that hauls a body up; firm clay does not.
#[test]
fn an_edge_bears_by_its_cohesion() {
    let sand = edge_bears(Pascals::new(2_000.0), Radians::new(0.6)).value();
    let clay = edge_bears(Pascals::new(40_000.0), Radians::new(0.35)).value();
    assert!(sand < 150.0 && clay > 1_000.0, "{sand} {clay}");
    // Without friction the wedge slides at 45 degrees, and holds twice the cohesion over the hand.
    let plain = edge_bears(Pascals::new(10_000.0), Radians::new(0.0)).value();
    assert!((plain - 2.0 * 10_000.0 * 0.15 * 0.09).abs() < 1e-6, "{plain}");
}

/// The hands carry most of the body on the way up: what an edge must bear.
#[test]
fn the_hands_bear_on_the_edge() {
    let mut t = trench(1.0, 0.30, 0.0);
    t.person.climb_over(&t.world, &t.edge).expect("they stand before it");
    let mut most: f64 = 0.0;
    let mut touches = Vec::new();
    while t.person.is_climbing_over() {
        t.step();
        for hand in [Segment::HandLeft, Segment::HandRight] {
            t.world.touches(t.person.body(hand).expect("hand"), &mut touches);
            most = most.max(touches.iter().map(|t| t.force.y).sum());
        }
    }
    eprintln!("a hand bears up to {most:.0} N");
    assert!((250.0..1_500.0).contains(&most), "{most}");
}
