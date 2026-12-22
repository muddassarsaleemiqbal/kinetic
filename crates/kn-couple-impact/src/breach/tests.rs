use kn_flood::{Compartment, Flooding, Opening, Room};
use kn_hydro::HydroMesh;
use kn_impact::{Character, Glazing, Kind, Panel};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::{CubicMeters, Joules, Meters, MetersPerSecondSquared, Pascals, Seconds, SquareMeters};

use super::{Breaches, Frame, Way};
use crate::panel::Fascia;

const G: f64 = 9.806_65;

/// A hull 10 × 2 × 4 m standing still with its middle at the sea's surface, one room 9.8 × 1.8 × 3.8 m in it, and one
/// opening from the sea into it.
fn hull() -> (World, BodyId, Flooding) {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let size = DVec3::new(10.0, 2.0, 4.0);
    let hull = world.add_body(&BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::IDENTITY)).unwrap();
    let inside = 0.5 * (size - DVec3::splat(0.2));
    let room = Compartment::new(HydroMesh::block(-inside, inside), CubicMeters::new(0.0));
    let way = Opening::round(DVec3::ZERO, Meters::new(0.0), [Room::Sea, Room::Compartment(0)]);
    (world, hull, Flooding::new(vec![room], vec![way]))
}

/// What runs in over a second, m³.
fn runs_in(flooding: &mut Flooding) -> f64 {
    let before = flooding.water().value();
    for _ in 0..60 {
        let pose = (DVec3::ZERO, DQuat::IDENTITY);
        flooding.step(pose, Meters::new(0.0), Seconds::new(1.0 / 60.0), MetersPerSecondSquared::new(G));
    }
    flooding.water().value() - before
}

/// A hull's 5 mm side struck at 0.6 m under the sea: whole, it lets nothing in; struck past its ductility, its torn
/// triangles are the opening, and in the first second it lets in Torricelli's `C_d A √(2 g H)` on them at that depth: 1 %.
#[test]
fn a_torn_side_lets_the_sea_in_by_its_own_hole() {
    let (world, hull, mut flooding) = hull();
    let plate = Panel {
        thickness: Meters::new(0.005),
        yield_strength: Pascals::new(235e6),
        ultimate: Pascals::new(360e6),
        ductility: 0.25,
        crease: 0.0,
        reach: Meters::new(0.4),
        character: Character::Ductile,
    };
    let side = Fascia::on(&world, (hull, DVec3::Z), (plate, Joules::new(100.0)), (50, 10), Meters::new(1.0)).unwrap();
    let mut sides = [side];
    let breaches = Breaches { hull, ways: vec![(0, Way::Sheet(0))] };
    breaches.read(&world, &sides, &[], &mut flooding);
    assert_eq!((flooding.openings()[0].area.value(), runs_in(&mut flooding)), (0.0, 0.0));
    sides[0].cage.strike(&plate, DVec3::new(0.0, -0.6, 0.0), Joules::new(2.0e5));
    breaches.read(&world, &sides, &[], &mut flooding);
    let hole = flooding.openings()[0];
    assert!(hole.area.value() > 0.05 && hole.area == sides[0].cage.hole(), "{} of hole", hole.area);
    assert!((hole.centre.y + 0.6).abs() < 0.05 && hole.centre.z > 0.9, "at {}", hole.centre);
    let want = 0.62 * hole.area.value() * (2.0 * G * -hole.centre.y).sqrt();
    let got = runs_in(&mut flooding);
    println!("{} m² torn, {got:.3} m³ in a second", hole.area.value());
    assert!((got / want - 1.0).abs() < 0.01, "{got} m³ in a second, by hand {want}");
}

/// A door 1 m by 2 m in a bulkhead: shut it passes nothing; swung 20° its gaps are the chord at its edge, 0.347 m by its 2 m,
/// and the triangles over and under it, 0.342 m² together: 1.037 m². Past about 40° the frame's own 2 m² is the least.
#[test]
fn a_door_passes_what_it_stands_open() {
    let (mut world, hull, mut flooding) = hull();
    let leaf = Shape::cuboid(DVec3::new(1.0, 2.0, 0.05));
    let mut desc = BodyDesc::dynamic(leaf, Material::STEEL, Pose::at(DVec3::new(0.5, 0.0, 0.0)));
    let rate = 20.0_f64.to_radians();
    (desc.velocity, desc.angular_velocity) = (DVec3::Z * -0.5 * rate, DVec3::Y * rate);
    let door = world.add_body(&desc).unwrap();
    world.set_group(door, 1);
    world.set_group(hull, 1);
    let edge = DVec3::new(-0.5, 0.0, 0.0);
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, edge, DVec3::Y);
    let joint = world.add_joint(hull, door, &hinge).unwrap();
    let frame = Frame { centre: DVec3::X * 0.5, width: Meters::new(1.0), height: Meters::new(2.0), facing: None };
    let breaches = Breaches { hull, ways: vec![(0, Way::Leaf { joint, shut: 0.0, frame })] };
    let mut open = |world: &World| {
        breaches.read(world, &[], &[], &mut flooding);
        flooding.openings()[0].area.value()
    };
    assert_eq!(open(&world), 0.0);
    for _ in 0..240 {
        world.step();
    }
    let a = open(&world);
    assert!((a - 1.0366).abs() < 0.01, "{a} m² open at 20°");
    for _ in 0..480 {
        world.step();
    }
    assert!((open(&world) - 2.0).abs() < 1e-9);
}

/// A side window 0.8 m by 0.5 m, laminated: cracked it holds the water out; torn it passes its tear, and a toughened one,
/// diced, the whole frame.
#[test]
fn a_broken_window_lets_in_what_broke_of_it() {
    let (world, hull, mut flooding) = hull();
    let frame = Frame { centre: DVec3::Z * 2.0, width: Meters::new(0.8), height: Meters::new(0.5), facing: None };
    let breaches = Breaches { hull, ways: vec![(0, Way::Pane(0, frame))] };
    let mut open = |pane: Glazing| {
        breaches.read(&world, &[], &[pane], &mut flooding);
        let o = flooding.openings()[0];
        (o.area, o.height)
    };
    let mut laminated = Glazing::new(Kind::Laminated { crack: 5.0, tear: 250.0 });
    laminated.strike(20.0);
    assert_eq!(open(laminated).0, SquareMeters::new(0.0));
    laminated.strike(500.0);
    let (torn, high) = open(laminated);
    assert!(torn.value() > 0.0 && torn.value() < 0.4 && high.value() < 0.5, "{torn} torn, {high} high");
    let mut toughened = Glazing::new(Kind::Toughened { dice: 20.0 });
    toughened.strike(30.0);
    let (whole, high) = open(toughened);
    assert!((whole.value() - 0.4).abs() < 1e-12 && high.value() == 0.5);
}
