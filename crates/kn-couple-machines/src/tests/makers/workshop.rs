//! MKR-02: a workshop's sub-panel, wired from the house: 20 m of 6 mm² behind a 32 A breaker, then a 30 mA residual-current
//! device and a 16 A type C breaker on 12 m of 2.5 mm² to the sockets.

use kn_math::Complex;
use kn_net_ac::{Breaker, Fault, FaultKind, Line, Load, ResidualCurrentDevice, Source};
use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_protection::{Curve, Residual};
use kn_units::{Amps, Henries, Ohms, RadiansPerSecond, Seconds, Volts, Watts};

use super::close;

const U0: f64 = 230.0;
const OMEGA: f64 = 100.0 * core::f64::consts::PI;
/// Copper at 20 °C, Ω mm²/m, for each conductor (IEC 60228's 6 and 2.5 mm²: 3.08 and 7.41 mΩ/m), and the reactance beside it.
const SUB_MAIN: (f64, f64) = (20.0, 3.08e-3);
const SOCKETS: (f64, f64) = (12.0, 7.41e-3);
const REACTANCE: f64 = 0.08e-3;
/// The service's own loop: half in its phase, half in its earth.
const EXTERNAL: f64 = 0.35;

/// The workshop: what guards it, and its farthest socket.
struct Workshop {
    net: Network<Complex>,
    upstream: Handle<Breaker>,
    socket: Handle<Breaker>,
    rcd: Handle<ResidualCurrentDevice>,
    /// The socket's phase, neutral and earth.
    at: [Node; 3],
    /// The supply's phase and neutral.
    supply: [Node; 2],
}

/// One phase's breaker, `line` to a new node.
fn breaker(net: &mut Network<Complex>, line: Node, rating: f64, curve: Curve) -> (Handle<Breaker>, Node) {
    let [out, b, c, d, e] = core::array::from_fn(|_| net.node(Domain::Electric));
    (net.add(Breaker::miniature([line, b, c, out, d, e], Amps::new(rating), curve)), out)
}

/// The workshop's wiring behind a 32 A breaker of `curve`, its copper `hot` times its resistance at 20 °C.
fn workshop(curve: Curve, hot: f64) -> Workshop {
    let mut net = Network::<Complex>::default();
    net.set_frequency(RadiansPerSecond::new(OMEGA));
    let phases: [Node; 3] = core::array::from_fn(|_| net.node(Domain::Electric));
    let star = [phases[0], phases[1], phases[2], Node::REFERENCE];
    net.add(Source::balanced(star, Volts::new(U0), 0.0, Ohms::new(1e-4), Henries::ZERO));
    let run = |net: &mut Network<Complex>, from: &[Node], ohms: f64, reactance: f64| -> Vec<Node> {
        let to: Vec<Node> = from.iter().map(|_| net.node(Domain::Electric)).collect();
        net.add(Line::new(from, &to, Ohms::new(ohms), Henries::new(reactance / OMEGA)));
        to
    };
    // The service: its loop is in the phase and the earth; the neutral is taken as the meter reads it, at the supply.
    let service = run(&mut net, &[phases[0], Node::REFERENCE], EXTERNAL / 2.0, 0.0);
    let (upstream, a) = breaker(&mut net, service[0], 32.0, curve);
    let (length, per) = SUB_MAIN;
    let main = run(&mut net, &[a, Node::REFERENCE, service[1]], hot * length * per, length * REACTANCE);
    let after: [Node; 2] = core::array::from_fn(|_| net.node(Domain::Electric));
    let law = Residual::general(Amps::new(0.030));
    let rcd = net.add(ResidualCurrentDevice::new(&[main[0], main[1]], &after, law));
    let (socket, b) = breaker(&mut net, after[0], 16.0, Curve::C);
    let (length, per) = SOCKETS;
    let end = run(&mut net, &[b, after[1], main[2]], hot * length * per, length * REACTANCE);
    Workshop { upstream, socket, rcd, at: [end[0], end[1], end[2]], supply: [service[0], Node::REFERENCE], net }
}

/// How long until the residual-current device opens, stepping `dt`, up to a second.
fn time_to_open(w: &mut Workshop, dt: Seconds) -> Option<f64> {
    (1..=1000_u32).map(|k| f64::from(k) * dt.value()).take_while(|&t| t <= 1.0).find(|_| {
        w.net.step(dt).unwrap();
        !w.net.get(w.rcd).unwrap().closed()
    })
}

/// A saw and its extractor, 16 A at a power factor of 0.90: the volts lost between the meter and the socket are IEC
/// 60364-5-52 Annex G's `2 L I (ρ₁ cos φ / S + λ sin φ)`, 2.18 V in the sub-main and 3.12 V in the socket's cable (its hot
/// copper, 0.0225 Ω mm²/m, is 1.218 and 1.215 times IEC 60228's at 20 °C). 1 %, and nothing trips in a minute.
#[test]
fn mkr_02_the_saw_loses_five_volts_and_trips_nothing() {
    let mut w = workshop(Curve::B, 1.2163);
    // The load is a star's phase A; its others stand on the reference.
    let load = [w.at[0], w.at[1], w.at[1], w.at[1]];
    let power = [Watts::new(16.0 * U0 * 0.90), Watts::ZERO, Watts::ZERO];
    let saw = w.net.add(Load::star(load, power, 0.90, Volts::new(U0), OMEGA));
    for _ in 0..60 {
        w.net.step(Seconds::new(1.0)).unwrap();
    }
    let volts = |a: Node, b: Node| (w.net.potential(a) - w.net.potential(b)).abs();
    let lost = volts(w.supply[0], w.supply[1]) - volts(w.at[0], w.at[1]);
    let current = w.net.get(saw).unwrap().currents()[0].value();
    let want = |(length, area): (f64, f64)| {
        2.0 * length * current * (0.0225 * 0.90 / area + REACTANCE * libm::sqrt(1.0 - 0.81))
    };
    let by_hand = want((20.0, 6.0)) + want((12.0, 2.5));
    println!("{current:.2} A, {lost:.3} V lost; by hand {by_hand:.3} V, at 16 A {:.3} V", by_hand * 16.0 / current);
    assert!(close(by_hand * 16.0 / current, 5.31, 0.01), "{by_hand}");
    assert!(close(lost, by_hand, 0.01), "{lost} V lost, not {by_hand}");
    assert!(w.net.get(w.upstream).unwrap().closed() && w.net.get(w.socket).unwrap().closed());
    assert!(w.net.get(w.rcd).unwrap().closed(), "a healthy saw tripped the residual-current device");
}

/// A phase bolted to earth at the farthest socket, its copper at 70 °C (1.2 times cold): `Z_s` = 0.35 + 1.2 (2 × 20 × 3.08 +
/// 2 × 12 × 7.41) × 10⁻³ = 0.711 Ω and 323 A, past the 16 A type C's 160 A, which opens within a cycle (IEC 60364-4-41 allows
/// 0.4 s). 323 A is past a 32 A type B's 160 A as well: it opens with it, and the whole workshop goes dark. What keeps the
/// lights on is a type D upstream, which waits for 320 to 640 A (IEC 60898-1 Table 7). 1 %.
#[test]
fn mkr_02_a_bolted_fault_clears_at_once_and_only_a_type_d_upstream_holds() {
    let by_hand = EXTERNAL + 1.2 * 2.0 * (SUB_MAIN.0 * SUB_MAIN.1 + SOCKETS.0 * SOCKETS.1);
    assert!(close(by_hand, 0.711, 0.01), "{by_hand}");
    for (curve, holds) in [(Curve::B, false), (Curve::D, true)] {
        let mut w = workshop(curve, 1.2);
        let spare = w.net.node(Domain::Electric);
        let fault = w.net.add(Fault::new([w.at[0], spare, spare, w.at[2]]));
        let dt = Seconds::new(0.02);
        w.net.step(dt).unwrap();
        assert!(w.net.get(w.socket).unwrap().closed());
        w.net.get_mut(fault).unwrap().kind = FaultKind::LineToEarth;
        w.net.step(dt).unwrap();
        let through = w.net.get(fault).unwrap().currents()[0].value();
        println!("{through:.1} A into a bolted fault, Z_s {:.3} Ω", U0 / through);
        assert!(close(through, 323.0, 0.01), "{through} A");
        assert!(!w.net.get(w.socket).unwrap().closed(), "the socket's breaker held {through} A");
        assert_eq!(w.net.get(w.upstream).unwrap().closed(), holds, "a 32 A {curve:?} upstream");
        w.net.step(dt).unwrap();
        assert!(w.net.get(fault).unwrap().currents()[0].value() < 1e-3, "not cleared");
    }
}

/// A damp saw leaking 45 mA to earth: the 30 mA device opens within IEC 61008-1 Table 1's 0.30 s, and at 150 mA, five times
/// its rating, within 0.04 s; 16 A of breaker never feels either.
#[test]
fn mkr_02_a_leaking_saw_opens_the_residual_current_device_alone() {
    let dt = Seconds::new(1e-3);
    for (leak, within) in [(0.045, 0.30), (0.150, 0.04)] {
        let mut w = workshop(Curve::B, 1.2);
        for _ in 0..50 {
            w.net.step(dt).unwrap();
        }
        w.net.add(Line::new(&[w.at[0]], &[w.at[2]], Ohms::new(U0 / leak), Henries::ZERO));
        let opened = time_to_open(&mut w, dt).unwrap();
        println!("{:.0} mA to earth: opened after {:.0} ms", leak * 1e3, opened * 1e3);
        assert!(opened <= within, "{leak} A took {opened} s");
        assert!(w.net.get(w.rcd).unwrap().tripped() && w.net.get(w.socket).unwrap().closed());
    }
}
