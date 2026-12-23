//! The pistons of brakes in oil, the valve that charges their accumulators, and the shuttle that feeds a parking brake.

use kn_net_core::{Ctx, Element, Handle, Network, Node};
use kn_units::{
    CubicMeters, CubicMetersPerSecond, Meters, Newtons, NewtonsPerMeter, Pascals, RadiansPerSecond, Seconds,
    SquareMeters,
};

use super::super::actuate::{run, slopes_hold};
use super::super::close;
use super::{DT, LPM, OIL, area, nodes, pump};
use crate::{Accumulator, Check, DiscPiston, DiscPistonSpec, Orifice, Relief, Shuttle, Unloader, Volume};

const BAR: f64 = 1e5;

/// 100 cm² on 5 kN of springs, 1.2 mm of clearance, a pack of 400 MN/m.
const SPEC: DiscPistonSpec = DiscPistonSpec {
    area: SquareMeters::new(0.01),
    springs: Newtons::new(5e3),
    clearance: Meters::new(1.2e-3),
    stiffness: NewtonsPerMeter::new(4e8),
};

/// By hand: 5 bar beats the springs, and at 5.4 it has gone through the clearance and swallowed 12 cm³. At 60 bar the other 54.6, on 100 cm²,
/// clamp the discs with 54.6 kN and squeeze them 0.1365 mm, 1.365 cm³ more; half a millimetre worn off takes 5 cm³ more. A parking brake's
/// springs hold with all their force until oil lifts them, with half at half their pressure, and let go at 5 bar.
#[test]
fn a_disc_brakes_piston_swallows_its_clearance_and_clamps_with_the_rest() {
    let ctx = Ctx { dt: Seconds::new(DT), omega: RadiansPerSecond::ZERO };
    let at = |piston: &mut DiscPiston, bar: f64| {
        piston.commit(&ctx, &[bar * BAR]);
        (piston.clamp().value(), 1e6 * piston.contents().value())
    };
    let mut service = DiscPiston::pressed(Node::REFERENCE, SPEC);
    assert!(close(service.beats().value(), 5.0 * BAR, 1e-12));
    let near = |(force, held): (f64, f64), by_hand: (f64, f64)| {
        assert!((force - by_hand.0).abs() < 1.0 && (held - by_hand.1).abs() < 1e-3, "{force} N, {held} cm³");
    };
    near(at(&mut service, 4.0), (0.0, 0.0));
    near(at(&mut service, 5.4), (0.0, 12.0));
    near(at(&mut service, 60.0), (54_600.0, 13.365));
    slopes_hold("a service brake", &service, &[[4.0 * BAR], [5.2 * BAR], [60.0 * BAR]]);
    service.wear(Meters::new(5e-4));
    near(at(&mut service, 60.0), (54_600.0, 18.365));
    let mut parks = DiscPiston::sprung(Node::REFERENCE, SPEC);
    near((parks.clamp().value(), 0.0), (5_000.0, 0.0));
    near(at(&mut parks, 2.5), (2_500.0, 0.0625));
    near(at(&mut parks, 6.0), (0.0, 12.125));
    slopes_hold("a parking brake", &parks, &[[2.5 * BAR], [5.2 * BAR], [60.0 * BAR]]);
}

/// A charging valve between 115 and 145 bar keeps two accumulators there, the one that leaks too, for it goes by the lower; its pump idles in
/// between. What a shuttle feeds follows whichever has more, and comes down with them when both are let go.
#[test]
fn a_charging_valve_keeps_the_lower_accumulator_up() {
    let mut net = Network::<f64>::default();
    let [line, a, b, out] = nodes(&mut net);
    pump(&mut net, line, 10.0);
    net.add(Volume::new(line, CubicMeters::new(1e-4), OIL));
    net.add(Volume::new(out, CubicMeters::new(1e-4), OIL));
    let flow = CubicMetersPerSecond::new(10.0 * LPM);
    net.add(Relief::new(line, Node::REFERENCE, Pascals::from_bar(190.0), flow));
    let mut holes: Vec<Handle<Orifice>> = Vec::new();
    for (n, hole) in [(a, 0.0), (b, 0.1)] {
        net.add(Accumulator::new(n, CubicMeters::new(2e-4), Pascals::from_bar(55.0)).isothermal());
        net.add(Check::new(line, n, Pascals::from_bar(0.5), flow));
        holes.push(net.add(Orifice::new(n, Node::REFERENCE, area(hole), OIL)));
    }
    let [low, high] = [115.0, 145.0].map(Pascals::from_bar);
    let valve = net.add(Unloader::new([line, Node::REFERENCE, a], high, low, area(20.0), OIL).and(b));
    net.add(Shuttle::new([a, b, out], area(3.0), OIL));
    let shuttle = Shuttle::new([a, b, out], area(3.0), OIL);
    slopes_hold("a shuttle", &shuttle, &[[100.0 * BAR, 90.0 * BAR, 99.0 * BAR], [90.0 * BAR, 90.1 * BAR, 85.0 * BAR]]);
    run(&mut net, 4.0);
    let (mut lowest, mut highest, mut idle, mut steps) = (f64::INFINITY, 0.0_f64, 0.0, 0.0);
    for _ in 0..2400 {
        run(&mut net, DT);
        let bars = [a, b].map(|n| net.potential(n) / BAR);
        (lowest, highest) = (lowest.min(bars[0]).min(bars[1]), highest.max(bars[0]).max(bars[1]));
        idle += if net.get(valve).unwrap().unloads() { 1.0 } else { 0.0 };
        steps += 1.0;
    }
    println!("{lowest:.1} to {highest:.1} bar, its pump idle {:.0} % of the time", 100.0 * idle / steps);
    assert!(lowest > 112.0 && highest < 152.0 && idle > 0.7 * steps, "{lowest} to {highest}, {idle}");
    // One line burst, then the pump stopped and the other's too.
    net.get_mut(holes[1]).unwrap().set_area(area(40.0));
    run(&mut net, 1.0);
    let [has, burst, fed] = [a, b, out].map(|n| net.potential(n) / BAR);
    assert!(burst < 60.0 && has > 100.0 && close(fed, has, 0.01), "{has} {burst} {fed}");
    net.get_mut(holes[0]).unwrap().set_area(area(40.0));
    run(&mut net, 1.0);
    assert!(net.potential(out) / BAR < 60.0);
}
