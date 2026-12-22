//! A 12 V pump at its design point, its float, and the sea that comes back through a drowned outlet.

use kn_flood::{Compartment, Flooding};
use kn_hydro::HydroMesh;
use kn_math::{DQuat, DVec3};
use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_dc::Battery;
use kn_units::{
    Amps, Coulombs, CubicMeters, CubicMetersPerSecond, Henries, KilogramMetersSquared, KilogramsPerCubicMeter, Meters,
    MetersPerSecondSquared, Ohms, RadiansPerSecond, Seconds, VoltSecondsPerRadian,
};

use super::{BilgePump, Impeller, Place, Rating};

const POSE: (DVec3, DQuat) = (DVec3::ZERO, DQuat::IDENTITY);
const DT: Seconds = Seconds::new(1.0 / 60.0);

/// 60 m³ an hour against 2 m of lift and half a metre of hose at 300 rad/s, 0.55 efficient: `ρ g Q H / (η ω)` = 2.54 N·m,
/// 70.5 A of a 0.036 V·s/rad motor, which wants `10.8 + 1.4` V: what a charged battery holds at that current.
fn rating() -> Rating {
    Rating {
        impeller: Impeller {
            speed: RadiansPerSecond::new(300.0),
            flow: CubicMetersPerSecond::new(1.0 / 60.0),
            head: Meters::new(2.5),
            efficiency: 0.55,
            hose: Meters::new(0.5),
            inertia: KilogramMetersSquared::new(1e-3),
        },
        motor: VoltSecondsPerRadian::new(0.036),
        armature: (Ohms::new(0.02), Henries::new(1e-4)),
        fuse: Amps::new(120.0),
    }
}

/// A room 5 × 2 × 4 m with its floor 1 m under the sea, and `water` in it.
struct Boat {
    net: Network<f64>,
    supply: Node,
    battery: Handle<Battery>,
    pump: BilgePump,
    hold: Flooding,
}

impl Boat {
    fn new(water: f64, outlet: f64, check: bool) -> Self {
        let mut net = Network::<f64>::default();
        let supply = net.node(Domain::Electric);
        let charge = Coulombs::from_amp_hours(200.0);
        let battery = net.add(Battery::lead_acid(supply, Node::REFERENCE, 6, Ohms::new(0.005), charge));
        let place = Place {
            room: 0,
            sump: DVec3::new(0.0, -1.0, 0.0),
            float: Meters::new(0.1),
            outlet: DVec3::new(0.0, outlet, 2.0),
            check,
        };
        let pump = BilgePump::new(&mut net, supply, rating(), place);
        let shell = HydroMesh::block(DVec3::new(-2.5, -1.0, -2.0), DVec3::new(2.5, 1.0, 2.0));
        let hold = Flooding::new(vec![Compartment::new(shell, CubicMeters::new(water))], Vec::new());
        Self { net, supply, battery, pump, hold }
    }

    /// Runs it for `seconds`; what went overboard, m³.
    fn run(&mut self, seconds: u32) -> f64 {
        let around = (KilogramsPerCubicMeter::new(1025.0), MetersPerSecondSquared::new(9.806_65), Meters::new(0.0));
        let mut out = 0.0;
        for _ in 0..seconds * 60 {
            self.pump.ask(&mut self.net, &self.hold, POSE);
            self.net.step(DT).unwrap();
            out += self.pump.turn(&self.net, &mut self.hold, POSE, around, DT).value();
        }
        out
    }
}

/// With its water 2 m under the outlet it runs near its design point, 16.7 L/s for 70 A. The float then stops it
/// 1 cm over the floor, 0.2 m³ left in, and the battery is down by what it drew.
#[test]
fn it_empties_its_room_on_its_battery_and_stops() {
    let mut boat = Boat::new(4.0, 1.2, true);
    assert!(boat.run(10) > 0.1);
    let (flow, current) = (boat.pump.pump.flow().value(), boat.net.get(boat.battery).unwrap().current().value());
    println!("{:.2} L/s, {current:.1} A, {:.0} rad/s", flow * 1e3, boat.pump.pump.speed().value());
    assert!((flow * 60.0 - 1.0).abs() < 0.06 && (current / 70.5 - 1.0).abs() < 0.06, "{flow} m³/s, {current} A");
    let _ = boat.run(300);
    let left = boat.hold.water().value();
    assert!((left - 0.2).abs() < 0.01 && boat.pump.pump.speed().value() < 5.0, "{left} m³ left");
    let drawn = 1.0 - boat.net.get(boat.battery).unwrap().state_of_charge();
    assert!((drawn * 200.0 * 3_600.0 / 70.5 / (3.8 * 60.0) - 1.0).abs() < 0.15, "{drawn} drawn");
}

/// Against a leak that keeps up with it, it draws a 5 A·h battery flat in four minutes and stops, and the room fills.
#[test]
fn it_stops_when_its_battery_is_flat() {
    let mut boat = Boat::new(20.0, 1.2, true);
    if let Some(battery) = boat.net.get_mut(boat.battery) {
        *battery = Battery::lead_acid(boat.supply, Node::REFERENCE, 6, Ohms::new(0.005), Coulombs::from_amp_hours(5.0));
    }
    let mut out = [0.0; 6];
    for minute in &mut out {
        for _ in 0..60 {
            *minute += boat.run(1);
            boat.hold.pour(0, CubicMeters::new(1.0 / 60.0));
        }
    }
    println!("{out:.3?} m³ a minute");
    assert!(out[0] > 1.0 && out[5] < 0.05 * out[0], "{out:?}");
}

/// An outlet half a metre under the sea and a pump at rest: with a check valve nothing comes back; without one the sea runs
/// in through the hose, until it stands as high inside, by `√(lift / (0.5 · 2.5 + 0.5))` of the design's flow at first.
#[test]
fn the_sea_siphons_in_through_a_drowned_outlet() {
    let mut shut = Boat::new(0.5, -0.5, true);
    assert_eq!(shut.run(5), 0.0);
    let mut open = Boat::new(0.5, -0.5, false);
    let first = open.run(1);
    let by_hand = -f64::sqrt((1.0 - 0.025) / (0.5 * 2.5 + 0.5)) / 60.0;
    assert!((first / by_hand - 1.0).abs() < 0.01, "{first} against {by_hand}");
}
