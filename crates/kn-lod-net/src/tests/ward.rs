//! LOD-09 (`lod-networks.md` §8): a vehicle's 12 V network round the tiers, LOD0 → LOD1 → LOD2 → LOD1 → LOD0, against
//! its twin kept at LOD0 throughout.

use kn_net_core::{Domain, Handle, Network, Node, PortMotion};
use kn_net_dc::{Alternator, Battery, DcMotor, Fuse, Lamp, Resistor, Saturation};
use kn_units::{Amps, Coulombs, Henries, Ohms, Radians, RadiansPerSecond, Seconds, VoltSecondsPerRadian, Volts, Watts};

use crate::{MOST_DEGREE, Reduction, Ward};

const DT: Seconds = Seconds::new(1.0 / 240.0);

/// The vehicle: its handles and the element sets reduced at LOD1 (the cables) and at LOD2 (everything behind the
/// fuse).
struct Vehicle {
    net: Network<f64>,
    battery: Handle<Battery>,
    alternator: Handle<Alternator>,
    fuse: Handle<Fuse>,
    lamp: Handle<Lamp>,
    bus: Node,
    cables: Vec<usize>,
    behind: Vec<usize>,
}

/// A 12 V, 60 Ah battery (10 mΩ) on the bus with an alternator (the regulator's 14.4 V) and a cooling fan on a 30 mΩ
/// lead (a permanent-magnet motor, k = 0.01 V·s/rad, 1 Ω, 1 mH, turning at 300 rad/s); behind a 15 A fuse, a 10 mΩ
/// cable to a junction feeds two 55 W lamps on 20 mΩ cables.
fn vehicle() -> Vehicle {
    let mut net = Network::<f64>::default();
    let [bus, fed, junction, first, second, fan] = [(); 6].map(|()| net.node(Domain::Electric));
    let battery = net.add(Battery::lead_acid(bus, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
    let saturation = Saturation { saturated: 1.0, knee: Amps::new(3.0), residual: 0.02 };
    let alternator = net.add(Alternator::new(
        (bus, Node::REFERENCE),
        VoltSecondsPerRadian::new(0.164),
        (Ohms::new(0.05), Henries::new(2.8e-4), 6),
        (Ohms::new(3.0), Henries::new(0.3), saturation),
    ));
    net.add(Resistor::new(bus, fan, Ohms::new(0.03)));
    let motor = net.add(DcMotor::new(
        fan,
        Node::REFERENCE,
        VoltSecondsPerRadian::new(0.01),
        Ohms::new(1.0),
        Henries::new(1e-3),
    ));
    let turning = |rate| PortMotion::Turning { angle: Radians::new(0.0), rate: RadiansPerSecond::new(rate) };
    net.set_motion(motor, turning(300.0));
    net.set_motion(alternator, turning(0.0));
    let fuse = net.add(Fuse::blade(bus, fed, Amps::new(15.0)));
    let cables = vec![
        net.add(Resistor::new(fed, junction, Ohms::new(0.01))).index(),
        net.add(Resistor::new(junction, first, Ohms::new(0.02))).index(),
        net.add(Resistor::new(junction, second, Ohms::new(0.02))).index(),
    ];
    let lamp = net.add(Lamp::new(first, Node::REFERENCE, Volts::new(12.0), Watts::new(55.0)));
    let other = net.add(Lamp::new(second, Node::REFERENCE, Volts::new(12.0), Watts::new(55.0)));
    let mut behind = cables.clone();
    behind.extend([fuse.index(), lamp.index(), other.index()]);
    Vehicle { net, battery, alternator, fuse, lamp, bus, cables, behind }
}

/// Two minutes, the engine started at 75 s (the alternator to 2,000 rpm): 0–20 s at LOD0, 20–40 s at LOD1 (the cables
/// Kron-reduced), 40–80 s at LOD2 (a Ward equivalent on the bus at 30 Hz, taken again when the bus leaves a 2 % band),
/// 80–100 s at LOD1 and the rest at LOD0. By hand the lamps and fan draw about 18.5 A, so the battery gives some
/// 1,300 C before the engine starts. The equivalent is taken twice (at demotion, and when the started alternator lifts
/// the bus out of the band); the battery's charge at the end matches the twin's to 0.2 % of what it gave, the bus's
/// voltage to 0.5 %; the fuse never blows; and the lamp's current on return is within 5 % of the twin's (its
/// filament's heat waited while parked).
#[test]
fn a_vehicle_round_the_tiers_keeps_its_battery() {
    let (mut car, mut twin) = (vehicle(), vehicle());
    let (lod1, lod2, back1, back0, start) = (4_800u64, 9_600, 19_200, 24_000, 18_000);
    let mut reduced: Option<Reduction<f64>> = None;
    let mut ward: Option<Ward<f64>> = None;
    let (mut spike, mut lowest, mut taken): (f64, f64, u32) = (0.0, f64::MAX, 0);
    for tick in 1..=28_800u64 {
        if tick == start + 1 {
            for v in [&mut car, &mut twin] {
                let rate = RadiansPerSecond::new(2_000.0 * core::f64::consts::PI / 30.0);
                v.net.set_motion(v.alternator, PortMotion::Turning { angle: Radians::new(0.0), rate });
            }
        }
        twin.net.step(DT).unwrap();
        if let Some(w) = ward.as_mut() {
            w.tick(&mut car.net, tick, DT).unwrap();
        } else {
            car.net.step(DT).unwrap();
        }
        match tick {
            t if t == lod1 || t == back1 => {
                if let Some(w) = ward.take() {
                    w.promote(&mut car.net, tick, DT).unwrap();
                }
                reduced = Some(Reduction::attach(&mut car.net, &car.cables, MOST_DEGREE).unwrap());
            }
            t if t == lod2 => {
                if let Some(r) = reduced.take() {
                    r.detach(&mut car.net);
                }
                ward = Some(Ward::demote(&mut car.net, &car.behind, (8, 3, tick), 0.02).unwrap());
            }
            t if t == back0 => {
                if let Some(r) = reduced.take() {
                    r.detach(&mut car.net);
                }
            }
            t if t == back1 + 1 => {
                let (a, b) = (lamp_current(&car), lamp_current(&twin));
                spike = (a - b).abs() / b;
            }
            _ => {}
        }
        lowest = lowest.min(twin.net.get(twin.battery).unwrap().charge().value());
        if tick == back1 - 1 {
            taken = ward.as_ref().map_or(0, Ward::taken);
        }
    }
    let charge = |v: &Vehicle| v.net.get(v.battery).unwrap().charge().value();
    let full = Coulombs::from_amp_hours(60.0).value();
    let (got, want) = (charge(&car), charge(&twin));
    let moved = full - lowest;
    let (bus, twin_bus) = (car.net.potential(car.bus), twin.net.potential(twin.bus));
    println!("charge {got:.2} C against {want:.2} C (gave {moved:.1} C); bus {bus:.4} V, twin {twin_bus:.4} V");
    assert_eq!(taken, 2, "the equivalent taken at demotion and again when the engine started");
    assert!((got - want).abs() <= 0.002 * moved, "charge {got} C against {want} C");
    assert!((bus - twin_bus).abs() <= 0.005 * twin_bus);
    assert!(!car.net.get(car.fuse).unwrap().blown());
    assert!(spike <= 0.05, "lamp current on return {spike}");
}

/// The first lamp's current.
fn lamp_current(v: &Vehicle) -> f64 {
    v.net.get(v.lamp).unwrap().current().value()
}
