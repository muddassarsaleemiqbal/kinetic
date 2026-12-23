//! The pole, its wires and whoever walks up to them.

use super::*;

/// At 60 km/h nine tonnes snap the pole; its rusted wires, asked to stop it, part, and what lies on wet ground trips the substation, which puts it back on twice and then leaves it off.
#[test]
fn a_truck_brings_a_live_wire_down() {
    let mut p = PoleCrash::new(Wreckers::default()).unwrap();
    p.run(0.3);
    let before = p.reading();
    assert!(!before.broken && before.parted == [0, 0] && before.live && before.leaks < 0.1, "{before:?}");
    p.run(1.5);
    println!("{:?}", p.reading());
    p.run(43.0);
    let r = p.reading();
    println!("{r:?}");
    assert!(r.broken && r.speed < 1.0 && r.parted[0] > 0 && r.locked && r.trips == 3 && !r.live);
}

/// Let roll against it at 3 km/h, it leaves the pole standing.
#[test]
fn a_truck_that_rolls_against_it_leaves_it_standing() {
    let mut p = PoleCrash::new(Wreckers { speed: 3.0, ..Wreckers::default() }).unwrap();
    p.run(15.0);
    println!("{:?}", p.reading());
    assert!(p.reading().speed < 0.1 && !p.reading().broken && p.reading().live && p.reading().parted == [0, 0]);
}

/// On a dry road the relay sees nothing and the wire lies there live. On wet ground, before it trips, a person who walks up to it falls some metres off, and one who shuffles gets closer.
#[test]
fn a_dry_road_keeps_it_live_and_wet_ground_throws_who_walks_up() {
    let mut p = PoleCrash::new(Wreckers { ground: Footing::Road, ..Wreckers::default() }).unwrap();
    p.run(30.0);
    println!("{:?}", p.reading());
    assert!(p.reading().parted[0] > 0 && p.reading().live && p.reading().trips == 0 && p.reading().leaks < 1.0);
    let falls = |shuffles: bool| {
        let mut p = PoleCrash::new(Wreckers::default()).unwrap();
        p.shuffles = shuffles;
        while p.reading().parted[0] == 0 && p.reading().time < 10.0 {
            p.step();
        }
        let mut near = 40.0_f64;
        while !p.reading().walker.3 && p.reading().time < 30.0 {
            p.walk(0.1);
            p.step();
            if p.reading().live {
                near = near.min(p.reading().walker.0);
            }
        }
        println!("shuffles {shuffles}: {near:.1} m, {:?}", p.reading());
        near
    };
    let (walks, shuffles) = (falls(false), falls(true));
    assert!(walks > 3.0 && shuffles < 0.5 * walks, "{walks} m, {shuffles} m");
}
