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
