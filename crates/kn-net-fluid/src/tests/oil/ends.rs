//! A cylinder's cushioned end, a quick coupling's two halves, and a section's load check.

use kn_net_core::{Network, Node, PortDrive, PortMotion};
use kn_units::{CubicMetersPerSecond, Meters, MetersPerSecond, Newtons, Radians, RadiansPerSecond, SquareMeters};

use super::super::actuate::slopes_hold;
use super::{DT, LPM, OIL, area, nodes, pump, run};
use crate::{Cushion, Cylinder, Orifice, QuickCoupling, SectionalValve};

const BAR: f64 = 1e5;

#[test]
fn their_slopes_are_their_flows() {
    let n = Node::REFERENCE;
    let mut c = Cushion::new([n, n], area(50.0), (area(0.3), Meters::new(0.02)), OIL);
    for left in [1.0, 0.012, 0.0] {
        c.set_left(Meters::new(left));
        slopes_hold("a cushion", &c, &[[80.0 * BAR, 10.0 * BAR], [10.0 * BAR, 80.0 * BAR]]);
    }
    let mut q = QuickCoupling::new([n, n], area(100.0), area(150.0), OIL);
    slopes_hold("a coupling", &q, &[[80.0 * BAR, 79.0 * BAR]]);
    let _ = q.part();
    slopes_hold("a coupling apart", &q, &[[80.0 * BAR, 0.0]]);
    let v = SectionalValve::new([n; 6], area(50.0), area(200.0), OIL).blocked().checked();
    slopes_hold("a checked section", &v, &[[5e5, 0.0, 5e5, 0.0, 90e5, 2e5], [5e5, 0.0, 95e5, 0.0, 90e5, 2e5]]);
}

/// 5 t run into the end of a 100 mm bore at 0.2 m/s: without its cushion it hits its cap as fast as it came, with it at a tenth of that,
/// braked by its own oil at less than the 300 bar such a cap is made for.
#[test]
fn a_cushion_stops_it_with_its_own_oil() {
    let lands = |spear: f64| {
        let mut net = Network::<f64>::default();
        let [chamber, port] = nodes::<2>(&mut net);
        net.add(Orifice::new(port, Node::REFERENCE, area(200.0), OIL));
        let c = net.add(Cushion::new([chamber, port], area(200.0), (area(4.0), Meters::new(spear)), OIL));
        let ram = Cylinder::new(chamber, Node::REFERENCE, Meters::new(0.1), Meters::new(0.05), Meters::new(0.5), OIL);
        let ram = net.add(ram);
        let (mut at, mut speed, mut most) = (0.1_f64, -0.2_f64, 0.0_f64);
        while at > 0.0 {
            net.get_mut(c).unwrap().set_left(Meters::new(at));
            net.set_motion(ram, PortMotion::Sliding { travel: Meters::new(at), rate: MetersPerSecond::new(speed) });
            assert!(net.solve(kn_units::Seconds::new(DT)).unwrap().converged);
            let Some(PortDrive::Force { force, damping }) = net.drive(ram) else { panic!("a cylinder pushes") };
            let next = (5_000.0 * speed + DT * (force.value() - 5_000.0)) / (5_000.0 + DT * damping.value());
            net.set_motion(ram, PortMotion::Sliding { travel: Meters::new(at), rate: MetersPerSecond::new(next) });
            net.commit();
            speed = next.min(-1e-3);
            at += DT * speed;
            most = most.max(net.potential(chamber) / BAR);
        }
        (speed, most)
    };
    let (bare, cushioned) = (lands(1e-6), lands(0.03));
    println!("bare {bare:.3?}, cushioned {cushioned:.3?}");
    assert!(bare.0 < -0.15 && cushioned.0 > -0.03 && cushioned.1 > 10.0 && cushioned.1 < 300.0);
}

/// Apart, neither half lets oil by; at 100 bar its poppet of 150 mm² takes 1,500 N more than its springs, and let down, a hand joins them.
#[test]
fn a_coupling_holds_its_pressure_against_a_hand() {
    let mut net = Network::<f64>::default();
    let [a, b] = nodes::<2>(&mut net);
    let q = net.add(QuickCoupling::new([a, b], area(100.0), area(150.0), OIL));
    let valve = net.add(Orifice::new(a, Node::REFERENCE, SquareMeters::ZERO, OIL));
    let spilt = net.get_mut(q).unwrap().part();
    assert!(spilt.value() > 0.0 && spilt.value() < 1e-6);
    let feeds = pump(&mut net, a, 1.0);
    while net.potential(a) < 100.0 * BAR {
        run(&mut net, DT);
    }
    net.set_motion(feeds, PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::ZERO });
    let shut = net.potential(a);
    run(&mut net, 5.0);
    let hand = Newtons::new(400.0);
    let c = net.get_mut(q).unwrap();
    assert!((c.held()[0].value() / shut - 1.0).abs() < 1e-3 && c.held()[1].value().abs() < 1.0);
    assert!(
        (c.takes().value() - 80.0 - 150e-6 * shut).abs() < 2.0
            && !c.join(hand)
            && c.flow() == CubicMetersPerSecond::ZERO
    );
    net.get_mut(valve).unwrap().set_area(area(1.0));
    run(&mut net, 2.0);
    assert!(net.get_mut(q).unwrap().join(hand));
    run(&mut net, 0.1);
    assert!(net.get(q).unwrap().held()[1].value() < BAR);
}

/// A load of 100 bar on a section cracked open while the gallery idles at 10: unchecked, its oil runs back into the gallery at 80 L/min and
/// more; checked, by drops, and none of the gallery's own flow is lost to the check.
#[test]
fn a_load_check_keeps_a_load_up() {
    let n = Node::REFERENCE;
    let through = |v: SectionalValve, gallery: f64| {
        let mut v = v;
        v.command = 1.0;
        let ctx = super::Ctx { dt: super::Seconds::new(1.0), omega: RadiansPerSecond::ZERO };
        let at = [0.0, 0.0, gallery * BAR, 0.0, 100.0 * BAR, 0.0];
        (0..2).for_each(|_| super::Element::commit(&mut v, &ctx, &at));
        v.path_flows()[1].value() / LPM
    };
    let v = || SectionalValve::new([n; 6], area(35.0), area(200.0), OIL).blocked();
    let (back, held) = (through(v(), 10.0), through(v().checked(), 10.0));
    let (feeds, fed) = (through(v(), 110.0), through(v().checked(), 110.0));
    println!("{back:.1} and {held:.4} L/min back, {feeds:.1} and {fed:.1} in");
    assert!(back < -80.0 && held > -0.05 && held < 0.0 && feeds > 20.0 && (feeds - fed).abs() < 1e-9);
}
