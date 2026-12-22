//! Validation AC-12: a 230 V, 50 Hz final circuit's earth fault in each earthing system (IEC 60364-4-41 sections
//! 411.4 to 411.6, Table 41.1), behind a 16 A type B miniature breaker and, in TT, a 30 mA residual-current device.

use kn_math::Complex;
use kn_units::{Amps, Farads, Henries, Ohms, RadiansPerSecond, Seconds, Volts, Watts};

use crate::{
    Breaker, CapacitorStar, Fault, FaultKind, InsulationMonitor, Line, Load, ResidualCurrentDevice, Source, Touch,
};
use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_protection::{Curve, Residual};

/// 50 Hz.
const OMEGA: f64 = 100.0 * core::f64::consts::PI;
/// The phase voltage.
const U0: f64 = 230.0;

/// `true` if `got` is within `tolerance` (a fraction) of `want`.
fn close(got: f64, want: f64, tolerance: f64) -> bool {
    (got - want).abs() <= tolerance * want.abs()
}

/// A network at 50 Hz with a stiff 400/230 V source (0.1 mΩ a phase) whose star point is `star`.
fn supply(net: &mut Network<Complex>, star: Node) -> [Node; 3] {
    net.set_frequency(RadiansPerSecond::new(OMEGA));
    let p = [net.node(Domain::Electric), net.node(Domain::Electric), net.node(Domain::Electric)];
    net.add(Source::balanced([p[0], p[1], p[2], star], Volts::new(U0), 0.0, Ohms::new(1e-4), Henries::new(0.0)));
    p
}

/// A resistance from `a` to `b` (a conductor, an earth electrode).
fn resistor(net: &mut Network<Complex>, a: Node, b: Node, ohms: f64) {
    net.add(Line::new(&[a], &[b], Ohms::new(ohms), Henries::new(0.0)));
}

/// A 16 A type B miniature breaker from `line` to three new nodes.
fn mcb(net: &mut Network<Complex>, line: [Node; 3]) -> (Handle<Breaker>, [Node; 3]) {
    let out = [net.node(Domain::Electric), net.node(Domain::Electric), net.node(Domain::Electric)];
    let b = net.add(Breaker::miniature([line[0], line[1], line[2], out[0], out[1], out[2]], Amps::new(16.0), Curve::B));
    (b, out)
}

/// A fault point from `phase` to `exposed` (the other two terminals carry nothing in a line-to-earth fault).
fn fault(net: &mut Network<Complex>, phase: Node, exposed: Node) -> Handle<Fault> {
    let spare = net.node(Domain::Electric);
    net.add(Fault::new([phase, spare, spare, exposed]))
}

/// Steps until `open` reads true, up to a second; returns the time from the fault's step to the step that opened.
fn time_to_open(net: &mut Network<Complex>, dt: Seconds, open: impl Fn(&Network<Complex>) -> bool) -> Option<f64> {
    (1..=1000_u32).take_while(|&k| f64::from(k) * dt.value() <= 1.0).find_map(|k| {
        net.step(dt).unwrap();
        open(net).then(|| f64::from(k) * dt.value())
    })
}

/// (a) TN-S: phase A to its exposed part, `Z_s` = 0.80 Ω (0.40 Ω line out, 0.40 Ω protective conductor back to the
/// earthed star point), `I_f` = 230 / 0.80 = 287.5 A, past the breaker's 64 A magnetic release (type B, 3-5 In): it
/// opens in the fault's step, within Table 41.1's 0.4 s (and IEC 60898-1's 0.1 s). 1 %.
#[test]
fn ac_12_a_tn_s_earth_fault_trips_the_breaker_at_once() {
    let mut net = Network::<Complex>::default();
    let phases = supply(&mut net, Node::REFERENCE);
    let (mcb, out) = mcb(&mut net, phases);
    let (end, exposed) = (net.node(Domain::Electric), net.node(Domain::Electric));
    resistor(&mut net, out[0], end, 0.40);
    resistor(&mut net, exposed, Node::REFERENCE, 0.40);
    let f = fault(&mut net, end, exposed);
    let dt = Seconds::new(1.0 / 60.0);
    net.step(dt).unwrap();
    assert!(net.get(mcb).unwrap().closed());
    net.get_mut(f).unwrap().kind = FaultKind::LineToEarth;
    net.step(dt).unwrap();
    let i = net.get(f).unwrap().currents()[0].value();
    assert!(close(i, 287.5, 0.01), "{i} A");
    assert!(!net.get(mcb).unwrap().closed(), "the breaker held {i} A");
    net.step(dt).unwrap();
    assert!(net.get(f).unwrap().currents()[0].value() < 1e-3, "cleared");
}

/// (b) TT: the supply's star earthed through `R_B` = 10 Ω, the installation's exposed parts through `R_A` = 40 Ω,
/// 0.5 Ω of line: `Z_s` = 50.5 Ω, `I_f` = 230 / 50.5 = 4.554 A, the touch voltage `I_f R_A` = 182.2 V (past 50 V).
/// The breaker, carrying a 2 kW-a-phase load besides, holds; the 30 mA residual-current device, which read no
/// residual under the load alone, sees 152 `IΔn` and clears within 0.04 s (IEC 61008-1 Table 1; Table 41.1's TT
/// limit is 0.2 s), at a 60 Hz step and at a 1 ms one. 1 %.
#[test]
fn ac_12_b_tt_earth_fault_is_cleared_by_the_residual_current_device() {
    for dt in [1.0 / 60.0, 1e-3].map(Seconds::new) {
        let mut net = Network::<Complex>::default();
        let star = net.node(Domain::Electric);
        let phases = supply(&mut net, star);
        resistor(&mut net, star, Node::REFERENCE, 10.0);
        let after: [Node; 4] = core::array::from_fn(|_| net.node(Domain::Electric));
        let line = [phases[0], phases[1], phases[2], star];
        let rcd = net.add(ResidualCurrentDevice::new(&line, &after, Residual::general(Amps::new(0.030))));
        let (mcb, out) = mcb(&mut net, [after[0], after[1], after[2]]);
        net.add(Load::star([out[0], out[1], out[2], after[3]], [Watts::new(2e3); 3], 1.0, Volts::new(U0), OMEGA));
        let (end, exposed) = (net.node(Domain::Electric), net.node(Domain::Electric));
        resistor(&mut net, out[0], end, 0.5);
        resistor(&mut net, exposed, Node::REFERENCE, 40.0);
        let f = fault(&mut net, end, exposed);
        for _ in 0..3 {
            net.step(dt).unwrap();
        }
        let healthy = net.get(rcd).unwrap().residual().value();
        assert!(healthy < 1e-6 && net.get(rcd).unwrap().closed(), "{healthy} A of residual under the load");
        net.get_mut(f).unwrap().kind = FaultKind::LineToEarth;
        net.step(dt).unwrap();
        let i = net.get(f).unwrap().currents()[0].value();
        assert!(close(i, 230.0 / 50.5, 0.01), "{i} A");
        let touch = i * 40.0;
        assert!(close(touch, 182.2, 0.01), "touch voltage {touch} V");
        let residual = net.get(rcd).unwrap().residual().value();
        assert!(close(residual, i, 1e-3), "residual {residual} A against {i} A to earth");
        let opened = if net.get(rcd).unwrap().closed() {
            time_to_open(&mut net, dt, |n| !n.get(rcd).unwrap().closed()).unwrap() + dt.value()
        } else {
            dt.value()
        };
        assert!(opened <= 0.04, "cleared after {opened} s at a {} s step", dt.value());
        assert!(net.get(rcd).unwrap().tripped());
        assert!(net.get(mcb).unwrap().closed(), "the breaker opened on {i} A");
        net.step(dt).unwrap();
        assert!(net.get(f).unwrap().currents()[0].value() < 1e-6, "cleared");
    }
}

/// (c) IT: the supply's star point unearthed but for an insulation monitor's 100 kΩ, each phase 0.2 µF to earth, the
/// exposed parts on `R_A` = 20 Ω. A first fault, phase A to an exposed part, returns through the other two phases'
/// capacitance: `I_f` ≈ 230 · 3ωC = 43.35 mA, with the monitor's 2.3 mA beside it 43.41 mA, a touch voltage of
/// 0.87 V; the breaker holds, the supply stays live and the monitor alarms (section 411.6.3). A second fault, phase
/// B to an exposed part on the same protective conductor, is a phase-to-phase short through 0.8 Ω of line, 500 A:
/// the breaker opens at once. 1 %.
#[test]
fn ac_12_c_it_first_fault_alarms_and_second_trips() {
    let mut net = Network::<Complex>::default();
    let star = net.node(Domain::Electric);
    let phases = supply(&mut net, star);
    let imd = net.add(InsulationMonitor::new([star, Node::REFERENCE], Ohms::new(100e3), Volts::new(U0 / 2.0)));
    net.add(CapacitorStar::new([phases[0], phases[1], phases[2], Node::REFERENCE], Farads::new(0.2e-6)));
    let (mcb, out) = mcb(&mut net, phases);
    let ends: [Node; 3] = core::array::from_fn(|_| net.node(Domain::Electric));
    for k in 0..3 {
        resistor(&mut net, out[k], ends[k], 0.40);
    }
    let exposed = net.node(Domain::Electric);
    resistor(&mut net, exposed, Node::REFERENCE, 20.0);
    let first = fault(&mut net, ends[0], exposed);
    let second = fault(&mut net, ends[1], exposed);
    let dt = Seconds::new(1.0 / 60.0);
    net.step(dt).unwrap();
    assert!(!net.get(imd).unwrap().alarming(), "healthy: {} V", net.get(imd).unwrap().displacement().value());
    net.get_mut(first).unwrap().kind = FaultKind::LineToEarth;
    for _ in 0..30 {
        net.step(dt).unwrap();
    }
    let capacitive = U0 * 3.0 * OMEGA * 0.2e-6;
    let want = libm::hypot(capacitive, U0 / 100e3);
    let i = net.get(first).unwrap().currents()[0].value();
    assert!(close(i, want, 0.01) && close(i, 43.4e-3, 0.01), "{i} A, expected {want} A");
    let touch = i * 20.0;
    assert!(close(touch, 0.87, 0.01) && touch < 50.0, "touch voltage {touch} V");
    assert!(net.get(mcb).unwrap().closed(), "the first fault opened the breaker");
    assert!(net.get(imd).unwrap().alarming(), "no alarm at {} V", net.get(imd).unwrap().displacement().value());
    net.get_mut(second).unwrap().kind = FaultKind::LineToEarth;
    net.step(dt).unwrap();
    let i = net.get(second).unwrap().currents()[0].value();
    assert!(close(i, 400.0 / 0.80, 0.01), "{i} A on the second fault");
    assert!(!net.get(mcb).unwrap().closed(), "the second fault left the breaker closed");
}

/// PER-22: a hand on a live 230 V part of a TN-S circuit behind a 30 mA residual-current device, feet on earth. IEC 60479-1
/// by hand: on a bare wet floor, dry skin at 230 V is 0.8 (1,225 − 5 × 275 / 175) = 974 Ω, 236 mA; wet, 500 Ω, 460 mA. Both
/// are past 5 `IΔn`, and the device opens by its law, once 20 ms have passed, inside IEC 61008-1's 40 ms. In shoes on a dry
/// floor of 5 kΩ, 33.8 mA (the body's share 61 V, at 1,820 Ω) still opens it. In boots of 20 kΩ, 10.2 mA (26 V, at 2,580 Ω)
/// is under its 22.5 mA: it holds for as long as they hang on. 1.2 %.
#[test]
fn per_22_a_touch_trips_a_real_residual_current_device() {
    let dt = Seconds::new(1.0 / 240.0);
    for (floor, wet, want, trips) in
        [(0.0, 0.0, 0.236, true), (0.0, 1.0, 0.460, true), (5e3, 0.0, 0.0338, true), (20e3, 0.0, 0.0102, false)]
    {
        let mut net = Network::<Complex>::default();
        let phases = supply(&mut net, Node::REFERENCE);
        let after = [net.node(Domain::Electric), net.node(Domain::Electric)];
        let line = [phases[0], Node::REFERENCE];
        let law = Residual::general(Amps::new(0.030));
        let rcd = net.add(ResidualCurrentDevice::new(&line, &after, law));
        // A 2 kW heater beside them, from the phase to the neutral past the device.
        resistor(&mut net, after[0], after[1], U0 * U0 / 2e3);
        let person = net.add(Touch::new([after[0], Node::REFERENCE], Ohms::new(floor)));
        net.get_mut(person).unwrap().wet = wet;
        for _ in 0..24 {
            net.step(dt).unwrap();
        }
        assert!(net.get(rcd).unwrap().residual().value() < 1e-6 && net.get(person).unwrap().current().value() == 0.0);
        net.get_mut(person).unwrap().touching = true;
        assert!(net.step(dt).unwrap().converged);
        let (through, seen) = (net.get(person).unwrap().current(), net.get(rcd).unwrap().residual());
        assert!(close(through.value(), want, 0.012), "{through} through {floor} Ω of floor, not {want}");
        assert!(close(seen.value(), through.value(), 1e-4), "the device reads {seen} of {through}");
        let opened = time_to_open(&mut net, dt, |n| !n.get(rcd).unwrap().closed()).map(|t| t + dt.value());
        assert_eq!(opened.is_some(), trips, "{through} through its core");
        if let Some(t) = opened {
            assert!(t >= 0.02 && t < 0.02 + dt.value() + 1e-9, "opened after {t} s, not its law's 20 ms");
            net.step(dt).unwrap();
            assert!(net.get(person).unwrap().current().value() < 1e-6, "still shocked");
        }
    }
}
