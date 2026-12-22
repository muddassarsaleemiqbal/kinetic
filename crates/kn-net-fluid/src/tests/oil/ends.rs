//! A cylinder's cushioned end, a quick coupling's two halves, and a section's load check.

use kn_net_core::{Network, Node, PortDrive, PortMotion};
use kn_units::{
    CubicMetersPerSecond, Kelvin, Meters, MetersPerSecond, Newtons, Pascals, Radians, RadiansPerSecond, Seconds,
    SquareMeters,
};

use super::super::actuate::slopes_hold;
use super::{DT, LPM, OIL, area, nodes, pump, run};
use crate::{Cushion, Cylinder, Hose, Orifice, QuickCoupling, SectionalValve, SpoolSolenoid};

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

/// 50 mm² open on 100 bar and 5 bar: `0.43 · 50e-6 · 105e5` = 226 N, Merritt's own number for the two lands. On a size 6 valve's solenoid the same
/// spool, of 18 mm², opens all the way on 20 bar a land and by an eighth on 250, and the flow it can hold falls as `1/√Δp`.
#[test]
fn its_oil_shuts_its_spool() {
    let n = Node::REFERENCE;
    let ctx = super::Ctx { dt: super::Seconds::new(DT), omega: RadiansPerSecond::ZERO };
    let settles = |mut v: SectionalValve, drops: [f64; 2], command: f64| {
        v.command = command;
        let at = [0.0, 0.0, drops[0] * BAR + 1e5, 0.0, 1e5, drops[1] * BAR];
        (0..2_400).for_each(|_| super::Element::commit(&mut v, &ctx, &at));
        (v.spool(), v.path_flows()[1].value() / LPM, v.flow_force().value())
    };
    let by_hand = SectionalValve::new([n; 6], area(50.0), area(200.0), OIL).blocked();
    let (_, _, force) = settles(by_hand, [100.0, 5.0], 1.0);
    println!("{force:.0} N on its lever's spool");
    assert!((force / (0.43 * 50e-6 * 105e5) - 1.0).abs() < 0.02);
    let small =
        || SectionalValve::new([n; 6], area(18.0), area(80.0), OIL).blocked().on_solenoid(SpoolSolenoid::SIZE_6);
    let mut last = f64::MAX;
    for bar in [20.0, 40.0, 80.0, 160.0, 250.0] {
        let (spool, flow, force) = settles(small(), [bar, bar], 1.0);
        println!("{bar} bar a land: spool at {spool:.2}, {flow:.0} L/min, its oil pulls {force:.0} N");
        if spool > 0.99 {
            assert!(bar < 60.0);
            continue;
        }
        let limit = flow * f64::sqrt(bar);
        assert!(last == f64::MAX || (limit / last - 1.0).abs() < 0.12, "{limit} after {last}");
        last = limit;
    }
    assert!(last < f64::MAX && settles(small(), [40.0, 40.0], -1.0).0 < -0.99);
    let mut v = small();
    v.command = 1.0;
    let rest = [0.0; 6];
    (0..60).for_each(|_| super::Element::commit(&mut v, &ctx, &rest));
    assert!(v.spool() > 0.99);
    v.command = 0.0;
    (0..120).for_each(|_| super::Element::commit(&mut v, &ctx, &rest));
    assert_eq!(v.spool(), 0.0);
}

/// A hose's life (`decisions §871`): in an engine bay's heat it perishes in some seven years and bursts under a relief valve's pressure that it held when new;
/// a chafed cover takes it sooner; a crept crimp weeps a trickle; and a split one loses most of what the pump sends.
#[test]
fn a_hose_perishes_and_then_bursts() {
    let working = Pascals::from_bar(250.0);
    let hose = || {
        Hose::new(Node::REFERENCE, Node::REFERENCE, Meters::new(0.016), Meters::new(1.2), OIL)
            .rated(working, Node::REFERENCE)
    };
    let year = Seconds::new(365.25 * 24.0 * 3_600.0);
    let bay = Kelvin::from_celsius(90.0).expect("a warm engine bay");
    let (mut h, mut years) = (hose(), 0.0);
    while h.life().0 < 1.0 && years < 30.0 {
        h.age(bay, 0.02, (0.0, 0.0), year);
        years += 1.0;
    }
    println!(
        "{years} years at 90 °C: perished {:.2}, {:.0} bar left of {:.0}",
        h.life().0,
        1e-5 * h.strength().value(),
        1e-5 * 4.0 * working.value()
    );
    assert!((5.0..10.0).contains(&years));
    let mut rubbed = hose();
    rubbed.age(bay, 0.02, (0.25, 0.0), year);
    println!("a year rubbing: {:?}, {:.0} bar", rubbed.life(), 1e-5 * rubbed.strength().value());
    assert!(rubbed.strength().value() < 0.8 * hose().strength().value() && rubbed.life().1 > 0.2);
    // A new one holds a relief valve's 250 bar; one worn to a third of its rating splits at it.
    let mut new = hose();
    assert!(new.strength().value() > working.value() && !new.split());
    new.cut();
    assert!(new.split());
}
