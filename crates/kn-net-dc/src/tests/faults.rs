//! A compound machine against its closed form, and an alternator with a failed diode.

use kn_units::{Coulombs, Henries, Ohms, Radians, RadiansPerSecond, Seconds, VoltSecondsPerRadian};

use super::close;
use super::machines::spin;
use crate::{Alternator, Battery, DcMachine, DiodeFault, Field, Resistor, Saturation};
use kn_net_core::{Domain, Network, Node, PortMotion};

const DT: Seconds = Seconds::new(1.0 / 240.0);

fn battery(net: &mut Network<f64>, internal: f64) -> Node {
    let pos = net.node(Domain::Electric);
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(internal), Coulombs::from_amp_hours(6000.0)));
    pos
}

/// `machines-electric.md` §2.1 (Fitzgerald et al. §7.4). One machine (k = 0.05 V·s/rad, 0.2 Ω, a 6 Ω shunt field on
/// the curve `tanh(i / 2 A)`) shunt-wound, then with a 10 mΩ series field of 2 % of the shunt's turns helping it and
/// fighting it, loaded with 0.8 N·m from 12.72 V. Each settles where `k Φ(i_sh ± 0.02 i) i = τ` and
/// `ω = (V − R i) / (k Φ)` (bisection, 0.1 %): with load the cumulative machine sags more than the shunt one, and the
/// differential one runs faster than it.
#[test]
fn a_compound_field_sags_or_holds_its_speed_under_load() {
    let run = |turns: Option<f64>| {
        let mut net = Network::<f64>::default();
        let pos = battery(&mut net, 0.001);
        let (resistance, inductance) = (Ohms::new(6.0), Henries::new(0.5));
        let saturation = Saturation { saturated: 1.0, knee: kn_units::Amps::new(2.0), residual: 0.0 };
        let series = (Ohms::new(0.01), Henries::new(1e-5));
        let field = turns.map_or(Field::Shunt { resistance, inductance, saturation }, |turns| Field::Compound {
            resistance,
            inductance,
            series,
            turns,
            saturation,
        });
        let armature = (pos, Node::REFERENCE);
        let k = VoltSecondsPerRadian::new(0.05);
        let m = net.add(DcMachine::shunt(armature, armature, k, Ohms::new(0.2), Henries::new(1e-3), field));
        // The field first, then the load.
        spin(&mut net, m, (0.01, 0.0, 0.0), 240 * 10, |_, _| {});
        let w = spin(&mut net, m, (0.01, 0.8, 0.0), 240 * 20, |_, _| {});
        let v = net.potential(pos);
        let (n, r) = turns.map_or((0.0, 0.2), |n| (n, 0.21));
        let phi = |i: f64| 0.05 * ((v / 6.0 + n * i) / 2.0).tanh();
        let (mut lo, mut hi) = (0.0, 40.0);
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            if phi(mid) * mid < 0.8 { lo = mid } else { hi = mid }
        }
        let want = (v - r * lo) / phi(lo);
        assert!(close(w, want, 1e-3), "{turns:?}: {w} rad/s, want {want} at {lo} A");
        w
    };
    let (helped, shunt, fought) = (run(Some(0.02)), run(None), run(Some(-0.02)));
    println!("cumulative {helped:.1}, shunt {shunt:.1}, differential {fought:.1} rad/s");
    assert!(helped < 0.95 * shunt && fought > 1.03 * shunt);
}

/// An alternator (`the_alternator_cuts_in_regulates_and_limits_itself`'s) with a diode failed, its field held full by a
/// 0.1 Ω load. At a fast idle (1,500 rpm) an open diode costs a third of its current (the switched bridge: 0.67; 5
/// points) and by 6,000 rpm next to none; at 3,000 rpm a shorted one leaves about a seventh while the shaft still takes
/// three tenths of the sound machine's torque, its stator burning the rest. Stopped, only the shorted one drains the battery, by the field's
/// current.
#[test]
fn a_failed_diode_costs_output_and_a_shorted_one_drains_the_battery() {
    let run = |rpm: f64, load: f64, fault: Option<DiodeFault>| {
        let mut net = Network::<f64>::default();
        let pos = battery(&mut net, 0.01);
        net.add(Resistor::new(pos, Node::REFERENCE, Ohms::new(load)));
        let saturation = Saturation { saturated: 1.0, knee: kn_units::Amps::new(3.0), residual: 0.02 };
        let mut alternator = Alternator::new(
            (pos, Node::REFERENCE),
            VoltSecondsPerRadian::new(0.164),
            (Ohms::new(0.05), Henries::new(2.8e-4), 6),
            (Ohms::new(3.0), Henries::new(0.3), saturation),
        );
        alternator.set_diode_fault(fault);
        let a = net.add(alternator);
        let rate = RadiansPerSecond::new(rpm * core::f64::consts::PI / 30.0);
        net.set_motion(a, PortMotion::Turning { angle: Radians::ZERO, rate });
        for _ in 0..(240 * 5) {
            net.step(DT).unwrap();
        }
        let a = net.get(a).unwrap();
        let taken = -a.torque().value() * rate.value();
        assert!(taken >= net.potential(pos) * a.current().value() - 1e-3, "{fault:?} at {rpm}: {taken} W taken");
        (a.current().value(), -a.torque().value(), a.field_current().value())
    };
    let open = Some(DiodeFault::Open);
    let shorted = Some(DiodeFault::Shorted);
    let share = |rpm: f64, fault| run(rpm, 0.1, fault).0 / run(rpm, 0.1, None).0;
    let (idle, speed) = (share(1500.0, open), share(6000.0, open));
    println!("open: {idle:.2} at 1,500 rpm, {speed:.2} at 6,000");
    assert!((idle - 0.67).abs() < 0.05 && speed > 0.93, "{idle}, {speed}");
    let (well, short) = (run(3000.0, 0.1, None), run(3000.0, 0.1, shorted));
    println!("sound {well:?}, shorted {short:?} (A, N·m, field A)");
    assert!((0.1..0.2).contains(&(short.0 / well.0)) && short.1 > 0.3 * well.1);
    let stopped = [None, open, shorted].map(|f| run(0.0, 1e6, f));
    assert!(stopped[0].0.abs() < 1e-3 && stopped[1].0.abs() < 1e-3, "{stopped:?}");
    assert!(close(stopped[2].0, -stopped[2].2, 0.01) && stopped[2].0 < -3.0, "{stopped:?}");
}
