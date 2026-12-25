//! A box room 2 m each way, its floor 1 m under the sea, shut and holed.

use kn_hydro::HydroMesh;
use kn_math::{DQuat, DVec3};
use kn_units::{CubicMeters, Meters, MetersPerSecondSquared, Pascals, Seconds};

use crate::{Compartment, Flooding, Opening, Room};

const POSE: (DVec3, DQuat) = (DVec3::ZERO, DQuat::IDENTITY);
const AIR: Pascals = Pascals::new(101_325.0);

fn room(x: f64) -> Compartment {
    let corner = DVec3::new(x, -1.0, -1.0);
    Compartment::new(HydroMesh::block(corner, corner + DVec3::splat(2.0)), CubicMeters::new(0.0)).sealed(AIR)
}

/// Runs `hold` for `minutes` and gives each room's water depth over its floor.
fn depths(hold: &mut Flooding, minutes: u32) -> Vec<f64> {
    for _ in 0..minutes * 3_600 {
        let _ = hold.step(POSE, Meters::new(0.0), Seconds::new(1.0 / 60.0), MetersPerSecondSquared::new(9.806_65));
    }
    hold.compartments().iter().map(|c| c.sound(POSE).level.value() + 1.0).collect()
}

/// Holed at its floor, the water rises until the air, squeezed and cooled again to its walls' temperature, holds the sea:
/// `2 / (2 − h) = 1 + (ρ g / p)(1 − h)`, `h` = 0.1547 m. Its hatches opened, it fills to the sea's level. Holed in its side
/// instead, it bubbles its air out until its water covers the hole, half a metre up.
#[test]
fn shut_in_air_holds_the_sea_out_until_a_hatch_opens() {
    let hole = |up: f64| Opening::round(DVec3::Y * (up - 1.0), Meters::new(0.1), [Room::Sea, Room::Compartment(0)]);
    let mut low = Flooding::new(vec![room(-1.0)], vec![hole(0.05)]);
    let k = 1025.0 * 9.806_65 / 101_325.0;
    let (b, c) = (1.0 + 3.0 * k, 2.0 * k);
    let by_hand = (b - f64::sqrt(b * b - 4.0 * k * c)) / (2.0 * k);
    let held = depths(&mut low, 8)[0];
    assert!((held - by_hand).abs() < 1e-3 && (by_hand - 0.1547).abs() < 1e-3, "{held} against {by_hand}");
    low.vent();
    assert!((depths(&mut low, 15)[0] - 1.0).abs() < 1e-3);
    let mut high = Flooding::new(vec![room(-1.0)], vec![hole(0.45)]);
    let covered = depths(&mut high, 12)[0];
    assert!((covered - 0.5).abs() < 0.01, "{covered}");
}

/// Two shut rooms with an open door between them share their air: the sea in through one's floor squeezes both rooms'
/// air, so twice the water comes in before it holds, and the door's sill keeps the water in the first.
#[test]
fn rooms_joined_by_a_door_share_their_air() {
    let hole = Opening::round(DVec3::new(-1.0, -0.95, 0.0), Meters::new(0.1), [Room::Sea, Room::Compartment(0)]);
    let door = Opening {
        area: kn_units::SquareMeters::new(1.0),
        height: Meters::new(1.0),
        ..Opening::round(DVec3::Y * 0.4, Meters::new(1.0), [Room::Compartment(0), Room::Compartment(1)])
    };
    let mut hold = Flooding::new(vec![room(-2.0), room(0.0)], vec![hole, door]);
    let depth = depths(&mut hold, 6);
    // 4 / (4 − h) = 1 + k (1 − h) with h the depth in the first room.
    let k = 1025.0 * 9.806_65 / 101_325.0;
    let (b, c) = (1.0 + 5.0 * k, 4.0 * k);
    let by_hand = (b - f64::sqrt(b * b - 4.0 * k * c)) / (2.0 * k);
    assert!((depth[0] - by_hand).abs() < 1e-3 && depth[1] < 1e-6, "{depth:?} against {by_hand}");
}

/// Half its air's room taken in a tenth of a second, its pressure is `2^1.4` of what it was; an hour on it has given the heat up and stands at twice.
#[test]
fn squeezed_fast_it_presses_harder_until_it_cools() {
    let mut hold = Flooding::new(vec![room(0.0).sealed(Pascals::new(101_325.0))], Vec::new());
    let half = 0.5 * hold.compartments()[0].space().value();
    let pose = (DVec3::ZERO, DQuat::IDENTITY);
    let mut pressure = |pours: f64, dt: f64, steps: u32| {
        for _ in 0..steps {
            let _ = hold.pour(0, CubicMeters::new(pours));
            let _ = hold.step(pose, Meters::new(-9.0), Seconds::new(dt), MetersPerSecondSquared::new(9.81));
        }
        let c = &hold.compartments()[0];
        (c.air.unwrap().value() + c.warmth.0.value()) / c.space().value() / 101_325.0
    };
    let fast = pressure(half / 24.0, 1.0 / 240.0, 24);
    let slow = pressure(0.0, 1.0, 3600);
    assert!((fast / 2.0_f64.powf(1.4) - 1.0).abs() < 0.002, "{fast}");
    assert!((slow - 2.0).abs() < 1e-6, "{slow}");
}

/// A shut room half full of water, holed at its floor and lifted clear of the sea, runs dry as air bubbles in, though slower than a vented one: only the hole's own height drives the
/// water out, `C A √(2 g · 0.05)` = 4.8 l/s against the 20 l/s that a metre over it starts with.
#[test]
fn a_shut_room_lifted_out_of_the_sea_runs_dry() {
    let left = |vent: bool, seconds: u32| {
        let corner = DVec3::NEG_ONE;
        let half = Compartment::new(HydroMesh::block(corner, corner + DVec3::splat(2.0)), CubicMeters::new(4.0));
        let mut hold = Flooding::new(
            vec![half.sealed(AIR)],
            vec![Opening::round(DVec3::Y * -0.9, Meters::new(0.1), [Room::Sea, Room::Compartment(0)])],
        );
        if vent {
            hold.vent();
        }
        for _ in 0..seconds * 60 {
            let _ = hold.step(POSE, Meters::new(-9.0), Seconds::new(1.0 / 60.0), MetersPerSecondSquared::new(9.806_65));
        }
        hold.water().value()
    };
    let (shut, open) = (left(false, 300), left(true, 300));
    // The first of it the room gives as its air stretches: 0.35 m³ for 8.7 kPa in 4 m³.
    let by_hand = 4.0 - 300.0 * 0.62 * 0.007_854 * f64::sqrt(2.0 * 9.806_65 * 0.05);
    assert!((shut - by_hand).abs() < 0.4 && open < 0.7, "{shut} m³ left, {by_hand} by hand, {open} vented");
    assert!(left(false, 1_200) < 0.45, "it holds on to its water");
}

/// Air that bubbles from a shut room into the one next to it, through water over the door on that side, is that room's from then on.
#[test]
fn air_that_bubbles_into_the_next_room_stays_there() {
    let door = Opening::round(DVec3::Y * -0.8, Meters::new(0.2), [Room::Compartment(0), Room::Compartment(1)]);
    let [parted, joined] = [vec![], vec![door]].map(|doors| {
        let mut hold = Flooding::new(vec![room(-2.0).sealed(AIR * 3.0), room(0.0)], doors);
        let _ = hold.pour(1, CubicMeters::new(4.0));
        let _ = hold.step(POSE, Meters::new(-9.0), Seconds::new(1e-6), MetersPerSecondSquared::new(9.806_65));
        hold.compartments().iter().map(|c| c.air.unwrap().value() + c.warmth.0.value()).collect::<Vec<_>>()
    });
    let whole = |airs: &[f64]| airs.iter().sum::<f64>();
    assert!((whole(&joined) / whole(&parted) - 1.0).abs() < 1e-6, "{joined:?} where there was {parted:?}");
    // The first room's air, 0.7 m of water over the door harder than the second's.
    let (first, second) = (joined[0] / 8.0, joined[1] / 4.0);
    assert!((first - second - 1025.0 * 9.806_65 * 0.7).abs() < 20.0, "{first} and {second} Pa");
}
