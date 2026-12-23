//! A steering unit: its oil goes by the wheel's turn alone, by hand too, and stays with the wheel still.

use kn_net_core::{Element, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{CubicMetersPerSecond, Pascals, Radians, RadiansPerSecond, Seconds};

use super::super::actuate::slopes_hold;
use super::super::close;
use super::{DT, LPM, OIL, area, load, nodes, pump};
use crate::{Check, Orifice, PriorityValve, Relief, SteeringSpec, SteeringUnit};

const BAR: f64 = 1e5;
const TURN: f64 = core::f64::consts::TAU;

/// The wheel turned at `rate` rad/s for `seconds`; gives what went to the port that it fills, L, and the torque it takes at the end.
fn turn(net: &mut Network<f64>, unit: Handle<SteeringUnit>, rate: f64, seconds: f64) -> (f64, f64) {
    let (mut passed, mut angle, mut holds) = (0.0, 0.0, 0.0);
    for _ in 0..(seconds / DT).round() as usize {
        net.set_motion(unit, PortMotion::Turning { angle: Radians::new(angle), rate: RadiansPerSecond::new(rate) });
        assert!(net.solve(Seconds::new(DT)).unwrap().converged);
        let Some(PortDrive::Torque { torque, damping }) = net.drive(unit) else { panic!("a wheel turns") };
        holds = -(torque.value() - damping.value() * rate);
        net.commit();
        angle += rate * DT;
        passed += net.get(unit).unwrap().flow().value() * DT * 1e3;
    }
    (passed, holds)
}

/// 60 L/min to a priority valve, and to a unit of 500 cm³ a turn whose ram stands against `bar`; `pumped` or not.
fn unit(
    net: &mut Network<f64>,
    (pumped, bar, amplified): (bool, f64, f64),
) -> (Handle<SteeringUnit>, Handle<PriorityValve>, [Node; 2]) {
    let [p, cf, ef, ls, a, b] = nodes(net);
    if pumped {
        pump(net, p, 60.0);
    }
    let flow = CubicMetersPerSecond::new(60.0 * LPM);
    let first = net.add(PriorityValve::new([p, cf, ef, ls], Pascals::from_bar(7.0), area(100.0), OIL));
    net.add(Relief::new(p, Node::REFERENCE, Pascals::from_bar(210.0), flow));
    net.add(Orifice::new(ef, Node::REFERENCE, area(200.0), OIL));
    net.add(Check::new(Node::REFERENCE, cf, Pascals::from_bar(0.1), flow));
    let h =
        net.add(SteeringUnit::new([cf, Node::REFERENCE, a, b, ls], SteeringSpec::sized(500.0, 60.0, amplified), OIL));
    // The ram: what goes in at one end comes out of the other, against its load.
    load(net, a, bar);
    net.add(Orifice::new(b, Node::REFERENCE, area(50.0), OIL));
    (h, first, [cf, a])
}

#[test]
fn it_meters_by_the_wheels_turn_and_not_by_the_load() {
    for (bar, amplified) in [(20.0, 1.0), (150.0, 1.0), (100.0, 2.0)] {
        let mut net = Network::<f64>::default();
        let (h, first, _) = unit(&mut net, (true, bar, amplified));
        // Four turns in five seconds: 2 L through the gerotor, less what the spool takes to come ahead of the sleeve.
        let (passed, torque) = turn(&mut net, h, 0.8 * TURN, 5.0);
        let ahead = net.get(h).unwrap().ahead().value();
        println!("{bar} bar, {amplified}: {passed:.4} L, {torque:.2} N·m, {ahead:.3} rad ahead");
        assert!(close(passed, 0.5 * amplified * (4.0 - ahead / TURN), 0.01), "{passed}");
        assert!(torque < 2.0, "{torque}");
        let left = net.get(first).unwrap().flows()[1].value() / LPM;
        assert!((left - 60.0 + 24.0 * amplified).abs() < 0.6, "{left}");
        // The wheel stops, and so does the ram, its load still on it.
        turn(&mut net, h, 0.0, 0.5);
        let (crept, _) = turn(&mut net, h, 0.0, 2.0);
        assert!(crept.abs() < 1e-3, "{crept}");
    }
}

/// With no pump the gerotor is a hand pump: 7.96e-5 m³/rad takes 7.96 N·m for each bar that it raises, with the springs' 2 more; half a turn
/// a second gives 0.25 L/s, whatever its amplifier is.
#[test]
fn by_hand_it_is_a_pump() {
    let mut net = Network::<f64>::default();
    let (h, _, [cf, a]) = unit(&mut net, (false, 10.0, 2.0));
    let (_, torque) = turn(&mut net, h, 0.5 * TURN, 2.0);
    let flow = net.get(h).unwrap().flow().value() / LPM;
    let raised = (net.potential(a) - net.potential(cf)) / BAR;
    println!("{torque:.1} N·m, {flow:.2} L/min, raised {raised:.2} bar");
    // Its way in at the stop drops a quarter of 3.5 bar at half its rated flow.
    assert!((torque - 2.0 - 7.96 * raised - 7.96 * 0.875).abs() < 1.0, "{torque}");
    assert!(close(flow, 15.0, 0.02), "{flow}");
}

#[test]
fn its_slopes_are_its_flows() {
    let n = Node::REFERENCE;
    for (rate, amplified) in [(TURN, 1.0), (-TURN, 2.0), (0.5, 2.0)] {
        let mut v = SteeringUnit::new([n; 5], SteeringSpec::sized(500.0, 60.0, amplified), OIL);
        v.set_motion(rate, 0.0);
        let at = [120.0 * BAR, BAR, 100.0 * BAR, 90.0 * BAR, 60.0 * BAR];
        let ctx = kn_net_core::Ctx { dt: Seconds::new(DT), omega: RadiansPerSecond::ZERO };
        for _ in 0..8 {
            v.commit(&ctx, &at);
            slopes_hold("a steering unit", &v, &[at]);
        }
        for _ in 0..30 {
            v.commit(&ctx, &[0.0, BAR, 10.0 * BAR, 10.0 * BAR, 0.0]);
        }
        slopes_hold("a steering unit by hand", &v, &[[0.0, BAR, 10.0 * BAR, 9.0 * BAR, 0.0]]);
    }
}
