//! What a truck's air system has beside its service brakes: spring brakes, the valve that keeps a burst circuit from
//! taking the others with it, the compressor's governor and the dryer.

use kn_net_core::{Domain, Network, Node};
use kn_units::{Kilograms, KilogramsPerSecond, Pascals};

use super::actuate::{AMBIENT, DT, charged, run, slopes_hold, sonic};
use super::close;
use crate::{
    AIR, ATMOSPHERE, Diaphragm, Dryer, Governor, Overflow, PowerSpring, ProtectionValve, Receiver, SpringBrake, Supply,
    Valve, Walls, mixing_ratio, saturation,
};

const BAR: f64 = 1e5;

fn spring_brake(nodes: [Node; 2]) -> SpringBrake {
    let sizes = (Diaphragm::of_type(30.0), PowerSpring::of_type(30.0));
    SpringBrake::new(nodes, sizes, AIR, Walls::Isothermal, AMBIENT)
}

fn overflow(check: bool) -> Overflow {
    Overflow { closing: Pascals::from_bar(5.5), opening: Pascals::from_bar(7.3), check }
}

#[test]
fn the_air_systems_slopes_are_their_flows() {
    let earth = Node::REFERENCE;
    // Parked, its linings off the drum, held off, and with a foot on the pedal as well.
    let brake = spring_brake([earth; 2]);
    slopes_hold(
        "spring brake",
        &brake,
        &[[0.0, 1.0 * BAR], [0.0, 4.2 * BAR], [0.0, 6.0 * BAR], [3.0 * BAR, 2.0 * BAR], [5.0 * BAR, 8.0 * BAR]],
    );
    let valve = ProtectionValve::new(earth, &[(earth, overflow(false)), (earth, overflow(true))], sonic(2e-7), 0.35);
    slopes_hold(
        "protection valve",
        &valve,
        &[[8.0 * BAR, 6.0 * BAR, 0.0], [7.32 * BAR, 0.0, 7.0 * BAR], [6.0 * BAR, 7.0 * BAR, 7.0 * BAR]],
    );
    let governor =
        Governor::new(earth, earth, [Pascals::from_bar(7.0), Pascals::from_bar(8.5)], [sonic(2e-7); 2], 0.35);
    slopes_hold("governor", &governor, &[[8.0 * BAR, 7.5 * BAR, 0.0], [5.0 * BAR, 7.5 * BAR, 0.0]]);
}

/// A 30/30 spring brake by hand (type 30's 193.5 cm² on both sides, 9.5 kN of caged spring losing 64 N/mm, the return
/// spring's 300 N and 13 N/mm, the linings meeting at 25 mm on 750 N/mm):
/// - no air: `(9,500 − 300 + 18,750) / 827 N/mm` = 33.80 mm, 6.60 kN on the slack adjuster: parked;
/// - 5 bar on the pedal as well: 45.50 mm and 15.37 kN, the two together;
/// - hold-off air: at 3.70 bar the linings still drag, at 3.82 they are clear (3.76 by hand), and past 4.75 the
///   return spring has the rod home.
#[test]
fn a_spring_brake_parks_adds_and_lets_go() {
    let stands = |service: f64, hold: f64| {
        let mut net = Network::<f64>::default();
        let nodes = [(); 2].map(|()| net.node(Domain::Pneumatic));
        for (node, bar) in nodes.into_iter().zip([service, hold]) {
            net.add(charged(node, 1e5, bar));
        }
        let brake = net.add(spring_brake(nodes));
        run(&mut net, 0.1);
        let b = net.get(brake).unwrap();
        (b.stroke().value(), b.push().value())
    };
    let (x, push) = stands(0.0, 0.0);
    assert!(close(x, 33.797e-3, 1e-4) && close(push, 6_598.0, 1e-3), "parked at {x} m, {push} N");
    let (x, push) = stands(5.0, 0.0);
    assert!(close(x, 45.499e-3, 1e-4) && close(push, 15_374.0, 1e-3), "both at {x} m, {push} N");
    assert!(stands(0.0, 3.70).1 > 0.0 && stands(0.0, 3.82).1 == 0.0);
    assert!(stands(0.0, 4.70).0 > 0.0 && stands(0.0, 4.80).0 == 0.0);
}

/// Four circuits of 20 L charged through a protection valve that shuts at 5.5 bar and opens an empty circuit at 7.3. One
/// bursts with the compressor stopped: the two that may give air back fall together to between the two pressures, where the burst one's
/// valve shuts on what is left behind it, and the one with a check valve keeps its 8. The compressor running again, 5 g/s, the sound ones go up to 7.3, where the burst one's valve lifts
/// and blows the rest away, and stand there.
#[test]
fn a_burst_circuit_does_not_take_the_others() {
    let mut net = Network::<f64>::default();
    let inlet = net.node(Domain::Pneumatic);
    let nodes = [(); 4].map(|()| net.node(Domain::Pneumatic));
    net.add(charged(inlet, 4.0, 8.0));
    let tanks = nodes.map(|n| net.add(charged(n, 20.0, 8.0)));
    let circuits: Vec<_> = nodes.into_iter().zip([false, false, false, true]).map(|(n, c)| (n, overflow(c))).collect();
    let valve = net.add(ProtectionValve::new(inlet, &circuits, sonic(2.0e-7), 0.35));
    run(&mut net, 0.5);
    net.add(Valve::new(nodes[0], Node::REFERENCE, sonic(4.0e-7), 0.35));
    run(&mut net, 20.0);
    let bar = |net: &Network<f64>, k: usize| net.get::<Receiver>(tanks[k]).unwrap().pressure().value() / BAR;
    assert!(bar(&net, 0) < 0.05, "{} bar left in the burst one", bar(&net, 0));
    for k in [1, 2] {
        assert!((5.5..7.3).contains(&bar(&net, k)), "circuit {k} fell to {} bar", bar(&net, k));
    }
    assert!((bar(&net, 1) - bar(&net, 2)).abs() < 1e-3);
    assert!((bar(&net, 3) - 8.0).abs() < 0.01, "{} bar behind the check valve", bar(&net, 3));
    net.add(Supply::new(inlet, KilogramsPerSecond::new(5e-3)));
    run(&mut net, 60.0);
    for k in [1, 2] {
        assert!((7.2..7.4).contains(&bar(&net, k)), "circuit {k} filled to {} bar", bar(&net, k));
    }
    let lost = net.get(valve).unwrap().flows().next().unwrap().value();
    assert!(close(lost, 5e-3, 0.02), "{lost} kg/s to the burst one");
}

/// A compressor of 4 g/s on a 60 L system that loses 1 g/s: its governor loads it at 7 bar and unloads it at 8.5, so it
/// rests for `V Δp / (R T l)` = 106.9 s, blowing off all it makes, and fills for 37.3: `(V Δp + V_l p) / (R T (ṁ − l))`, its
/// half litre of line filled from nothing with the rest.
#[test]
fn a_governor_cycles_its_compressor() {
    let mut net = Network::<f64>::default();
    let [line, system] = [(); 2].map(|()| net.node(Domain::Pneumatic));
    net.add(charged(line, 0.5, 7.5));
    net.add(charged(system, 60.0, 7.5));
    net.add(Supply::new(line, KilogramsPerSecond::new(4e-3)));
    net.add(Supply::new(system, KilogramsPerSecond::new(-1e-3)));
    let cut = [Pascals::from_bar(7.0), Pascals::from_bar(8.5)];
    let governor = net.add(Governor::new(line, system, cut, [sonic(2.0e-7), sonic(2.0e-7)], 0.35));
    let (mut turns, mut was, mut t) = (Vec::new(), false, 0.0);
    while turns.len() < 4 && t < 400.0 {
        run(&mut net, DT);
        t += DT;
        let g = net.get(governor).unwrap();
        if g.unloaded() != was {
            turns.push(t);
            was = !was;
        }
    }
    let store = 0.060 * 1.5 * BAR / (AIR.constant.value() * AMBIENT.value());
    let (rest, fill) = (turns[1] - turns[0], turns[2] - turns[1]);
    assert!(close(rest, store / 1e-3, 0.01), "rested {rest} s of {}", store / 1e-3);
    let filled = store + 0.5e-3 * 8.5 * BAR / (AIR.constant.value() * AMBIENT.value());
    assert!(close(fill, filled / 3e-3, 0.01), "filled in {fill} s of {}", filled / 3e-3);
    assert!(close(net.get(governor).unwrap().flows().1.value(), 4e-3, 0.02));
}

/// Skarstrom's rule: air saturated at 20 °C and 8 bar, a kilogram a cycle through a cartridge that holds 50 g, and a
/// share of what it dried let back at the atmosphere. At the ratio of the absolute pressures, 11.2 %, the purge takes out
/// what the cycle put in; at half as much again it goes on drying to a hundredth of what came; at half of it the cartridge fills and
/// passes the water on.
#[test]
fn a_dryer_wants_its_purge_by_the_pressures() {
    let at = Pascals::new(8.0 * BAR + ATMOSPHERE.value());
    let wet = mixing_ratio(saturation(AMBIENT), at);
    let rule = ATMOSPHERE.value() / at.value();
    let after = |purge: f64| {
        let mut dryer = Dryer::new(Kilograms::new(0.050));
        let mut out = 0.0;
        for _ in 0..500 {
            // A cycle in tenths, so that the beads and the air part a little at a time.
            let mut water = 0.0;
            for _ in 0..10 {
                water += dryer.dry(Kilograms::new(0.1), wet, at, AMBIENT) * 0.1;
            }
            out = water;
            for _ in 0..10 {
                let _ = dryer.purge(Kilograms::new(0.1 * purge), water, ATMOSPHERE, AMBIENT);
            }
        }
        (out / wet, dryer.loading())
    };
    let (dry, short) = (after(1.5 * rule), after(0.5 * rule));
    assert!(dry.0 < 0.01, "{dry:?}");
    assert!(short.0 > 0.5, "{short:?}");
    let even = after(rule);
    assert!(dry.0 < even.0 && even.0 < short.0, "{dry:?}, {even:?}, {short:?}");
}
