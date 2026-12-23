//! DC-08's time constant, EM-01's series motor and cranking, a shunt machine's speed and the alternator.

use kn_units::{
    Amps, Coulombs, Henries, Kelvin, Ohms, Radians, RadiansPerSecond, Seconds, VoltSecondsPerRadian, Volts,
};

use super::close;
use crate::{Alternator, Battery, DcMachine, DcMotor, Field, Resistor, Saturation};
use kn_net_core::{Domain, Element, Handle, Network, Node, PortDrive, PortMotion};

const DT: Seconds = Seconds::new(1.0 / 240.0);

/// Turns `machine`'s shaft, a flywheel of `j` kg·m² against a load `τ₀ + c ω` (N·m, N·m·s/rad), for `steps` steps,
/// the drive applied implicitly as the multibody solver does; calls `each` with the speed after every step.
pub(super) fn spin<T: Element<f64>>(
    net: &mut Network<f64>,
    machine: Handle<T>,
    (j, load, c): (f64, f64, f64),
    steps: usize,
    mut each: impl FnMut(usize, f64),
) -> f64 {
    let (mut w, mut angle) = net.get(machine).map(|m| m.motion()).unwrap_or_default();
    for k in 0..steps {
        net.set_motion(machine, PortMotion::Turning { angle: Radians::new(angle), rate: RadiansPerSecond::new(w) });
        net.solve(DT).unwrap();
        let Some(PortDrive::Torque { torque, damping }) = net.drive(machine) else {
            panic!("a machine drives a shaft")
        };
        let dt = DT.value();
        w = (j * w + dt * (torque.value() - load)) / (j + dt * (damping.value() + c));
        angle += w * dt;
        net.set_motion(machine, PortMotion::Turning { angle: Radians::new(angle), rate: RadiansPerSecond::new(w) });
        net.commit();
        each(k, w);
    }
    w
}

/// DC-08's battery: 12.72 V behind 10 mΩ, large enough not to sag.
fn battery(net: &mut Network<f64>) -> Node {
    let pos = net.node(Domain::Electric);
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(6000.0)));
    pos
}

/// DC-08 (`validation.md`; Hughes & Drury §§3.2–3.4): k = 0.05 V·s/rad, R = 0.2 Ω, L = 1 mH on 12.72 V behind
/// 10 mΩ, a free 0.01 kg·m² flywheel. `τ_m = J R / k² = 0.84 s`, and at `t = τ_m` the speed is
/// `254.40 (1 − 1/e) = 160.81 rad/s` (2 %). The new machine also holds the stall torque (3.02857 N·m, 0.01 %) and the
/// no-load speed (254.40 rad/s, 0.1 %); the existing `DcMotor` is held to the time constant too.
#[test]
fn dc08_permanent_magnet_time_constant() {
    let k = VoltSecondsPerRadian::new(0.05);
    let want = 254.4 * (1.0 - (-1.0_f64).exp());
    let at_tau = |speeds: &[f64]| speeds.get(201).copied().unwrap_or_default();
    let mut net = Network::<f64>::default();
    let pos = battery(&mut net);
    let machine = net.add(DcMachine::permanent(pos, Node::REFERENCE, k, Ohms::new(0.2), Henries::new(1e-3)));
    for _ in 0..30 {
        net.step(DT).unwrap();
    }
    let stall = net.get(machine).unwrap().torque().value();
    assert!(close(stall, 3.028_571, 1e-4), "stall torque {stall} N·m");
    let mut net = Network::<f64>::default();
    let pos = battery(&mut net);
    let machine = net.add(DcMachine::permanent(pos, Node::REFERENCE, k, Ohms::new(0.2), Henries::new(1e-3)));
    let mut speeds = Vec::new();
    let w = spin(&mut net, machine, (0.01, 0.0, 0.0), 240 * 20, |_, w| speeds.push(w));
    assert!(close(at_tau(&speeds), want, 0.02), "ω(τ_m) {} rad/s, want {want}", at_tau(&speeds));
    assert!(close(w, 254.4, 1e-3), "no-load speed {w} rad/s");
    let mut net = Network::<f64>::default();
    let pos = battery(&mut net);
    let motor = net.add(DcMotor::new(pos, Node::REFERENCE, k, Ohms::new(0.2), Henries::new(1e-3)));
    let mut old = Vec::new();
    spin(&mut net, motor, (0.01, 0.0, 0.0), 240, |_, w| old.push(w));
    assert!(close(at_tau(&old), want, 0.02), "DcMotor ω(τ_m) {} rad/s, want {want}", at_tau(&old));
    println!(
        "DC-08: stall {stall:.5} N·m; ω(τ_m) {:.2} rad/s (DcMachine), {:.2} (DcMotor), closed form {want:.2}; \
         no-load {w:.3}",
        at_tau(&speeds),
        at_tau(&old)
    );
}

/// The test starter (estimates shaped like a 12 V car starter at its armature): k = 0.05 V·s/rad at `Φ = 1`, armature
/// 8 mΩ and 0.1 mH, series field 6 mΩ and 0.1 mH with `Φ = Φ_res + tanh(i / 300 A)`.
fn starter(pos: Node, residual: f64, brushes: bool) -> DcMachine {
    let field = Field::Series {
        resistance: Ohms::new(0.006),
        inductance: Henries::new(1e-4),
        saturation: Saturation { saturated: 1.0, knee: Amps::new(300.0), residual },
    };
    let k = VoltSecondsPerRadian::new(0.05);
    let m = DcMachine::series(pos, Node::REFERENCE, k, Ohms::new(0.008), Henries::new(1e-4), field);
    if brushes { m.with_brushes(Volts::new(1.0), Amps::new(20.0)) } else { m }
}

/// EM-01 (`machines-electric.md` §8.1; Fitzgerald et al. §7.5), stalled. A battery of `E` behind `R_b` drives the
/// series starter at stall: `i = E / (R_b + R_a + R_f)` and `τ = k Φ(i) i`. Unsaturated (no residual, `i` under a
/// tenth of the knee) `τ / i²` is `k / i_sat`, within 1 %; saturated (to 2.4 times the knee) the torque is the closed
/// form's within 1 %.
#[test]
fn em01_series_torque_goes_as_the_square_of_current() {
    for (cells, rb) in [(1_u8, 0.5), (1, 0.2), (2, 0.15), (6, 0.04), (6, 0.01)] {
        let mut net = Network::<f64>::default();
        let pos = net.node(Domain::Electric);
        let b =
            net.add(Battery::lead_acid(pos, Node::REFERENCE, cells, Ohms::new(rb), Coulombs::from_amp_hours(6000.0)));
        let m = net.add(starter(pos, 0.0, false));
        for _ in 0..240 {
            net.step(DT).unwrap();
        }
        let e = net.get(b).unwrap().emf().value();
        let i = e / (rb + 0.014);
        let want = 0.05 * (i / 300.0).tanh() * i;
        let (got_i, got) = (net.get(m).unwrap().current().value(), net.get(m).unwrap().torque().value());
        assert!(
            close(got_i, i, 1e-3) && close(got, want, 0.01),
            "{cells} cells, {rb} Ω: {got_i} A, {got} N·m vs {want}"
        );
        if i < 30.0 {
            let ratio = got / (got_i * got_i);
            assert!(close(ratio, 0.05 / 300.0, 0.01), "τ/i² {ratio} at {got_i} A");
        }
    }
}

/// EM-01's cranking under a sagging battery. The starter (with residual flux 0.05 and 1 V brushes) turns a 0.002
/// kg·m² armature against `τ = 2 N·m + 0.01 N·m·s/rad ω` from 12.72 V behind 10 mΩ. In the steady state the loop
/// `E − R_b i = R i + V_b(i) + k Φ(i) ω` and the shaft `k Φ(i) i = τ₀ + c ω` give one equation in `i`, solved by
/// bisection: speed, current and the battery's sagged voltage within 1 %.
#[test]
fn em01_steady_cranking_matches_the_closed_form() {
    let mut net = Network::<f64>::default();
    let pos = battery(&mut net);
    let m = net.add(starter(pos, 0.05, true));
    let w = spin(&mut net, m, (0.002, 2.0, 0.01), 240 * 10, |_, _| {});
    let i = net.get(m).unwrap().current().value();
    let phi = |i: f64| 0.05 * (0.05 + (i / 300.0).tanh());
    let speed = |i: f64| (phi(i) * i - 2.0) / 0.01;
    let loop_error = |i: f64| 12.72 - 0.024 * i - (i / 20.0).tanh() - phi(i) * speed(i);
    let (mut lo, mut hi) = (40.0, 1000.0);
    for _ in 0..100 {
        let mid = 0.5 * (lo + hi);
        if loop_error(mid) > 0.0 { lo = mid } else { hi = mid }
    }
    let (want_i, want_w) = (0.5 * (lo + hi), speed(0.5 * (lo + hi)));
    assert!(close(i, want_i, 0.01) && close(w, want_w, 0.01), "{i} A, {w} rad/s vs {want_i} A, {want_w} rad/s");
    let bus = 12.72 - 0.01 * i;
    println!("EM-01: cranking at {w:.1} rad/s ({want_w:.1}), {i:.1} A ({want_i:.1}); battery sags to {bus:.2} V");
}

/// A shunt machine, its field across the battery through `extra` ohms (0.5, then 6): unloaded it runs at `V / (k Φ(V / R_f))`, and
/// weakening the field (more resistance) raises the speed.
#[test]
fn a_weakened_shunt_field_raises_the_speed() {
    let run = |extra: f64| {
        let mut net = Network::<f64>::default();
        let pos = battery(&mut net);
        let f = net.node(Domain::Electric);
        net.add(Resistor::new(pos, f, Ohms::new(extra)));
        let field = Field::Shunt {
            resistance: Ohms::new(6.0),
            inductance: Henries::new(0.5),
            saturation: Saturation { saturated: 1.0, knee: Amps::new(2.0), residual: 0.0 },
        };
        let k = VoltSecondsPerRadian::new(0.05);
        let m = net.add(DcMachine::shunt(
            (pos, Node::REFERENCE),
            (f, Node::REFERENCE),
            k,
            Ohms::new(0.2),
            Henries::new(1e-3),
            field,
        ));
        let w = spin(&mut net, m, (0.01, 0.0, 0.0), 240 * 30, |_, _| {});
        let i_f = net.get(m).unwrap().field_current().value();
        let v = net.potential(pos);
        let want = v / (0.05 * (i_f / 2.0).tanh());
        assert!(close(w, want, 1e-3), "{extra} Ω: {w} rad/s vs {want}");
        assert!(close(i_f, v / (6.0 + extra), 1e-3), "field {i_f} A");
        w
    };
    let (full, weak) = (run(0.5), run(6.0));
    assert!(weak > 1.2 * full, "{full} → {weak} rad/s");
}

/// A 14 V alternator (estimates: `k` 0.164 V·s/rad, 6 pole pairs, stator 50 mΩ and 0.28 mH, field 3 Ω and 0.3 H
/// saturating at 3 A) on a 12.72 V battery behind 0.1 Ω (one near full, taking little charge) with a 1 Ω load.
/// Below cut-in (300 rpm) it gives nothing; at 3000 rpm its regulator holds 14.4 V; hot (50 °C) it holds 13.8 V. At
/// 18 000 rpm against a stiff battery (10 mΩ) and a 0.1 Ω load, its field full, it gives a little under
/// `k Φ / (p L_s)` (less the bus over the stator's impedance) and no more. Its shaft always takes at least the
/// electrical power it gives (to the bridge's smoothing, a milliwatt).
#[test]
fn the_alternator_cuts_in_regulates_and_limits_itself() {
    let run = |rpm: f64, celsius: f64, (load, internal): (f64, f64)| {
        let mut net = Network::<f64>::default();
        let pos = net.node(Domain::Electric);
        net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(internal), Coulombs::from_amp_hours(6000.0)));
        net.add(Resistor::new(pos, Node::REFERENCE, Ohms::new(load)));
        let saturation = Saturation { saturated: 1.0, knee: Amps::new(3.0), residual: 0.02 };
        let mut alt = Alternator::new(
            (pos, Node::REFERENCE),
            VoltSecondsPerRadian::new(0.164),
            (Ohms::new(0.05), Henries::new(2.8e-4), 6),
            (Ohms::new(3.0), Henries::new(0.3), saturation),
        );
        alt.set_temperature(Kelvin::from_celsius(celsius).unwrap());
        let a = net.add(alt);
        let w = rpm * core::f64::consts::PI / 30.0;
        net.set_motion(a, PortMotion::Turning { angle: Radians::new(0.0), rate: RadiansPerSecond::new(w) });
        for _ in 0..(240 * 10) {
            net.step(DT).unwrap();
        }
        let alt = net.get(a).unwrap();
        let (i, bus) = (alt.current().value(), net.potential(pos));
        assert!(
            -alt.torque().value() * w >= bus * i - 1e-3,
            "power in {} W, out {} W",
            -alt.torque().value() * w,
            bus * i
        );
        (i, bus, alt.duty())
    };
    let (idle, _, _) = run(300.0, 25.0, (1.0, 0.1));
    assert!(idle < 0.01, "below cut-in {idle} A");
    let (_, bus, duty) = run(3000.0, 25.0, (1.0, 0.1));
    assert!((bus - 14.4).abs() < 0.05 && duty > 0.0 && duty < 1.0, "bus {bus} V, duty {duty}");
    let (_, hot, _) = run(3000.0, 50.0, (1.0, 0.1));
    assert!((hot - 13.8).abs() < 0.05, "hot bus {hot} V");
    let (most, low, duty) = run(18_000.0, 25.0, (0.1, 0.01));
    let limit = 0.164 * (0.02 + (low / 3.0 / 3.0).tanh()) / (6.0 * 2.8e-4);
    assert!((duty - 1.0).abs() < 1e-12 && most < limit && most > 0.9 * limit, "{most} A at {low} V, limit {limit} A");
    println!("alternator: 14.4 V regulated at 3000 rpm ({bus:.3} V), {hot:.3} V at 50 °C; {most:.0} A at 18 000 rpm");
}

/// An alternator's brushes: at 3,000 rpm and its field's current they go by `i / Q + ω / Θ` a second. In their last tenth its field weakens, and off their rings it dies: the bus falls from its
/// regulator's 14.4 V to the battery's own.
#[test]
fn an_alternators_brushes_wear_out_and_its_field_dies() {
    let mut net = Network::<f64>::default();
    let pos = net.node(Domain::Electric);
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.05), Coulombs::from_amp_hours(60.0)));
    net.add(Resistor::new(pos, Node::REFERENCE, Ohms::new(1.0)));
    let field = Saturation { saturated: 1.0, knee: Amps::new(3.0), residual: 0.02 };
    let a = net.add(Alternator::new(
        (pos, Node::REFERENCE),
        VoltSecondsPerRadian::new(0.164),
        (Ohms::new(0.05), Henries::new(2.8e-4), 6),
        (Ohms::new(3.0), Henries::new(0.3), field),
    ));
    let rate = RadiansPerSecond::new(314.159);
    net.set_motion(a, PortMotion::Turning { angle: Radians::ZERO, rate });
    let mut run = |wear: f64| {
        let hours = Seconds::new(3_600.0 * wear);
        net.get_mut(a).unwrap().wear_brushes(rate, hours);
        for _ in 0..240 * 5 {
            net.step(DT).unwrap();
        }
        let alt = net.get(a).unwrap();
        (alt.brushes_worn(), alt.current().value(), net.potential(pos), alt.field_current().value())
    };
    let (_, given, bus, _) = run(0.0);
    let (worn, _, _, amps) = run(1_000.0);
    let hand = 3.6e6 * (amps / 2.5e8 + 314.159 / 1.5e10);
    assert!((worn / hand - 1.0).abs() < 0.02, "{worn} of {hand}");
    let (worn, _, low, none) = run(20_000.0);
    println!("{given:.1} A at {bus:.2} V, then {none:.1e} A of field at {low:.2} V");
    assert!((worn - 1.0).abs() < 1e-12 && none < 0.05 && low < 12.9 && bus > 14.2);
}

/// What M5's pack networks might cost (printed, not gated): a hundred packs, each a Thevenin line (the `Battery`
/// standing for the pack's `(E_eq, R_eq)`) driving a permanent-magnet machine on a turning shaft, in one network,
/// a 240 Hz step with every port linearised.
#[test]
fn m5_pack_network_cost_a_step() {
    let mut net = Network::<f64>::default();
    let k = VoltSecondsPerRadian::new(1.0);
    let motors: Vec<_> = (0..100)
        .map(|_| {
            let pos = net.node(Domain::Electric);
            net.add(Battery::lead_acid(pos, Node::REFERENCE, 175, Ohms::new(0.1), Coulombs::from_amp_hours(60.0)));
            net.add(DcMachine::permanent(pos, Node::REFERENCE, k, Ohms::new(0.05), Henries::new(1e-4)))
        })
        .collect();
    let steps = 480;
    let start = std::time::Instant::now();
    for s in 0..steps {
        for (n, &m) in motors.iter().enumerate() {
            let w = 300.0 + f64::from(u32::try_from((n + s) % 7).unwrap_or(0));
            net.set_motion(m, PortMotion::Turning { angle: Radians::new(0.0), rate: RadiansPerSecond::new(w) });
        }
        net.solve(DT).unwrap();
        for &m in &motors {
            std::hint::black_box(net.drive(m));
        }
        net.commit();
    }
    let per = start.elapsed().as_secs_f64() / f64::from(u32::try_from(steps).unwrap_or(1)) / 100.0 * 1e6;
    println!("M5 pack network a 240 Hz step: {per:.2} µs a pack (line, machine and port)");
}

/// Brushes that last 40 starts of a second at 400 A and 300 rad/s (a thousandth of a real starter's), half the wear the
/// arc's and half the rubbing's: 3.2 × 10⁴ C or 2.4 × 10⁴ rad alone. Held at 12 V and 200 rad/s its brushes go by `i / Q + ω / Θ` a
/// second; to nine tenths of their life it draws the same current, at 95 % half its contact is left, and past the end none.
#[test]
fn a_starters_brushes_wear_by_charge_and_turning_then_float() {
    let (charge, turning, rate) = (3.2e4, 2.4e4, 200.0);
    let mut net = Network::<f64>::default();
    let pos = battery(&mut net);
    let made = starter(pos, 0.05, true).with_brush_life(Coulombs::new(charge), Radians::new(turning));
    let m = net.add(made);
    let turn = PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(rate) };
    net.set_motion(m, turn);
    let mut current = |dt: f64, steps: u32| {
        for _ in 0..steps {
            net.step(Seconds::new(dt)).unwrap();
        }
        let m = net.get(m).unwrap();
        (m.current().value(), m.brushes_worn(), m.losses().map(|w| w.value()))
    };
    let (new, before, lost) = current(1.0 / 240.0, 24);
    let (_, after, _) = current(0.1, 1);
    assert!(close(after - before, 0.1 * (new / charge + rate / turning), 1e-6), "{}", after - before);
    // Its losses are its copper's and its brushes' volt.
    let brush = (new / 20.0).tanh() * new;
    assert!(close(lost[0], 0.008 * new * new + brush, 1e-9) && close(lost[1], 0.006 * new * new, 1e-9));
    let left = |worn: f64| (worn - after) / (new / charge + rate / turning);
    let (still, _, _) = current(left(0.89) / 1000.0, 1000);
    assert!(close(still, new, 1e-3), "{still} A of {new}");
    let mut worn = 0.89;
    while worn < 0.95 {
        worn = current(0.1, 1).1;
    }
    let (weak, _, _) = current(1.0 / 240.0, 24);
    assert!(weak < 0.9 * new && weak > 0.4 * new, "{weak} A of {new}");
    while worn < 1.0 {
        worn = current(0.5, 1).1;
    }
    let (none, _, _) = current(1.0 / 240.0, 24);
    println!("{new:.0} A, floating {weak:.0} A, then {none:.1e} A");
    assert!(none.abs() < 1e-3);
}

/// A series motor let go of its load has only its residual field to hold it, and runs up past the speed its armature
/// holds together at, 900 rad/s: its winding is open, and it turns down with no torque.
#[test]
fn a_series_motor_let_go_of_its_load_flies_apart() {
    let mut net = Network::<f64>::default();
    let pos = battery(&mut net);
    let m = net.add(starter(pos, 0.05, true).with_burst(RadiansPerSecond::new(900.0)));
    let loaded = spin(&mut net, m, (0.002, 2.0, 0.01), 240 * 5, |_, _| {});
    assert!(loaded < 600.0 && !net.get(m).unwrap().open(), "{loaded}");
    let let_go = spin(&mut net, m, (0.002, 0.02, 0.0), 240 * 5, |_, _| {});
    let m = net.get(m).unwrap();
    println!("loaded {loaded:.0} rad/s, let go {let_go:.0} rad/s");
    assert!(m.open() && m.torque().value().abs() < 1e-3);
}
