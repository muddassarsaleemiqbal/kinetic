//! DC: a battery, fuse and lamp, and a DC motor on a shaft.

use kn_units::{Amps, Coulombs, Henries, Ohms, Radians, RadiansPerSecond, Seconds, VoltSecondsPerRadian, Volts, Watts};

use crate::{Battery, DcMotor, Diode, Fuse, Lamp, Relay, Resistor, Switch};
use kn_net_core::{Domain, Network, Node, PortDrive, PortMotion};

mod charging;
mod faults;
mod insulated;
mod latency;
mod logic_unit;
mod machines;
mod solar;

/// `true` if `got` is within `tolerance` (a fraction) of `want`.
fn close(got: f64, want: f64, tolerance: f64) -> bool {
    (got - want).abs() <= tolerance * want.abs()
}

const DT: Seconds = Seconds::new(1.0 / 60.0);

/// A 12 V, 60 Ah battery (10 mΩ) feeds a 55 W, 12 V lamp through a 10 A blade fuse and a switch. By hand, the
/// filament settles where its electrical power equals its radiation: iterating `I = E / (R_s + R(T))`,
/// `K (T⁴ − T₀⁴) = I² R(T)` with `E = 12.72 V`, `R_s` = 18.5 mΩ, `R(T) = 2.618 Ω (T/2700 K)^1.2`, gives
/// T = 2,754 K, R = 2.681 Ω and I = 4.712 A. Then a 0.5 Ω fault in parallel draws 28.99 A (the filament cools a
/// little at the lower voltage, to 2.637 Ω), 2.899 times the fuse's rating. From the lamp's steady heat in its
/// element, `θ₀ = 0.4712^2.5`, the fuse's law (ISO 8820-3 bands) opens it after
/// `τ ln((m^a − θ₀) / (m^a − k^a))` = 0.318 s. Tolerances: 0.5 % on the current; the blow time to the step
/// (1/60 s) it falls in.
#[test]
fn a_lamp_lights_and_an_overload_blows_its_fuse_by_its_curve() {
    let mut net = Network::<f64>::default();
    let (pos, fused, switched) = (net.node(Domain::Electric), net.node(Domain::Electric), net.node(Domain::Electric));
    let battery = net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
    let fuse = net.add(Fuse::blade(pos, fused, Amps::new(10.0)));
    let switch = net.add(Switch::new(fused, switched));
    let lamp = net.add(Lamp::new(switched, Node::REFERENCE, Volts::new(12.0), Watts::new(55.0)));
    net.get_mut(switch).unwrap().closed = true;
    // Half a minute: the fuse's element forgets the switch-on surge (its time constant is 3 s).
    for _ in 0..1800 {
        net.step(DT).unwrap();
    }
    let i = net.get(lamp).unwrap().current().value();
    assert!(close(i, 4.712, 0.005), "lamp current {i} A");
    assert!(close(net.get(battery).unwrap().current().value(), i, 1e-6));
    assert!(!net.get(fuse).unwrap().blown(), "the lamp's switch-on surge must not blow the fuse");
    // The fault.
    let short = net.add(Resistor::new(switched, Node::REFERENCE, Ohms::new(0.5)));
    let mut steps = 0;
    while !net.get(fuse).unwrap().blown() && steps < 600 {
        net.step(DT).unwrap();
        steps += 1;
    }
    let t = net.get(fuse).unwrap().blew_after().unwrap().value();
    let want = 0.318_328;
    assert!(t >= want && t < want + DT.value(), "blew after {t} s, its curve {want} s");
    net.step(DT).unwrap();
    assert!(net.get(lamp).unwrap().current().value().abs() < 1e-6, "the lamp is out");
    assert!(net.get(short).unwrap().current().value().abs() < 1e-6);
}

/// A permanent-magnet motor, k = 0.05 V·s/rad, R = 0.2 Ω, L = 1 mH, straight across the same battery (10 mΩ).
/// By hand (Hughes & Drury, section 3.4): at stall `τ = k E / R` = 0.05 × 12.72 / 0.21 = 3.0286 N·m, and unloaded
/// it runs at `E / k` = 254.4 rad/s. A free 0.01 kg·m² flywheel is driven through the port's drive line, applied
/// implicitly as the multibody solver does, and must run up to that speed. Tolerances 0.01 % and 0.1 %.
#[test]
fn a_dc_motor_has_its_stall_torque_and_no_load_speed() {
    let mut net = Network::<f64>::default();
    let pos = net.node(Domain::Electric);
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(600.0)));
    let k = VoltSecondsPerRadian::new(0.05);
    let motor = net.add(DcMotor::new(pos, Node::REFERENCE, k, Ohms::new(0.2), Henries::new(1e-3)));
    // Held at stall long enough for the inductance's current to settle.
    for _ in 0..30 {
        net.step(DT).unwrap();
    }
    // The shaft held still: a port is linearised once the multibody side has given it a motion.
    net.set_motion(motor, PortMotion::Turning { angle: Radians::new(0.0), rate: RadiansPerSecond::new(0.0) });
    net.solve(DT).unwrap();
    let PortDrive::Torque { torque, .. } = net.drive(motor).unwrap() else { panic!("a motor drives a shaft") };
    net.commit();
    assert!(close(torque.value(), 3.028_571, 1e-4), "stall torque {} N·m", torque.value());
    // Run up a flywheel: J dω/dt = τ₀ − c ω, by backward Euler.
    let (j, mut w, mut angle) = (0.01, 0.0, 0.0);
    for _ in 0..1200 {
        net.set_motion(motor, PortMotion::Turning { angle: Radians::new(angle), rate: RadiansPerSecond::new(w) });
        net.solve(DT).unwrap();
        let PortDrive::Torque { torque, damping } = net.drive(motor).unwrap() else { panic!() };
        w = (j * w + DT.value() * torque.value()) / (j + DT.value() * damping.value());
        angle += w * DT.value();
        net.set_motion(motor, PortMotion::Turning { angle: Radians::new(angle), rate: RadiansPerSecond::new(w) });
        net.commit();
    }
    assert!(close(w, 254.4, 1e-3), "no-load speed {w} rad/s");
}

/// A 1 A rectifier (`I_s` = 1 nA, `n` = 1.5) in series with 10 Ω across the 12.72 V battery (10 mΩ). By hand,
/// iterating `I = (E − V)/R`, `V = n V_T ln(I/I_s + 1)` with `V_T` = 25.852 mV: V = 0.81035 V, I = 1.18978 A.
/// Reversed, it passes only its saturation current and leakage. Tolerances 0.01 % and 1 nA.
#[test]
fn a_diode_drops_its_shockley_voltage_and_blocks_reversed() {
    let mut net = Network::<f64>::default();
    let (pos, mid) = (net.node(Domain::Electric), net.node(Domain::Electric));
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(600.0)));
    net.add(Resistor::new(pos, mid, Ohms::new(10.0)));
    let diode = net.add(Diode::rectifier(mid, Node::REFERENCE));
    net.step(DT).unwrap();
    let d = net.get(diode).unwrap();
    assert!(close(d.voltage().value(), 0.810_345, 1e-4), "forward drop {} V", d.voltage().value());
    assert!(close(d.current().value(), 1.189_776, 1e-4), "forward current {} A", d.current().value());
    let mut back = Network::<f64>::default();
    let (pos, mid) = (back.node(Domain::Electric), back.node(Domain::Electric));
    back.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(600.0)));
    back.add(Resistor::new(pos, mid, Ohms::new(10.0)));
    let diode = back.add(Diode::rectifier(Node::REFERENCE, mid));
    back.step(DT).unwrap();
    let i = back.get(diode).unwrap().current().value();
    assert!(i.abs() < 1e-9 + 13e-12, "reverse current {i} A");
}

/// A nonlinear network solved again from its own answer (no commit between, so no element's state moved) converges
/// at the first stamp: Newton's step from there is within tolerance, which the factorisation already made shows, so
/// no second stamp is spent confirming it.
#[test]
fn a_network_solved_from_its_own_answer_converges_at_once() {
    let mut net = Network::<f64>::default();
    let (pos, mid) = (net.node(Domain::Electric), net.node(Domain::Electric));
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(600.0)));
    net.add(Resistor::new(pos, mid, Ohms::new(10.0)));
    net.add(Diode::rectifier(mid, Node::REFERENCE));
    assert!(net.solve(DT).unwrap().converged);
    let again = net.solve(DT).unwrap();
    assert!(again.converged && again.iterations == 1, "{again:?}");
}

/// An automotive relay (85 Ω, 0.2 H coil, `τ = L/R` = 2.353 ms; pull-in 75 % of 141.2 mA = 105.9 mA, 5 ms to
/// operate) switched on across a 12.72 V battery (10 mΩ) at 240 steps a second (validation case DC-05). By hand, the
/// coil settles towards `12.72 / (85 + 0.01)` = 149.63 mA and after one step carries `E (1 − e) / R / (1 + r (1 − e)
/// / R)` = 124.17 mA, `e = exp(−Δt/τ)` = 0.17019; it crosses the pull-in at `−τ ln(1 − 105.9/149.63)` = 2.89 ms,
/// so the contact closes at 7.89 ms, at the end of the second step (8.33 ms), the first after it. Backward Euler
/// gave 95.6 mA after one step and closed it at 12.5 ms (issue #50). Its 1 Ω load then shares the battery's 10 mΩ
/// with the coil: `V = E / (1 + r (1/85 + 1/1.005))` = 12.5932 V, 12.5306 A through the contact and 148.2 mA in the
/// coil. Opened, it releases. Tolerance 0.01 %.
#[test]
fn a_relay_pulls_in_after_its_operate_time_and_carries_its_load() {
    let dt = Seconds::new(1.0 / 240.0);
    let mut net = Network::<f64>::default();
    let (pos, coil, load) = (net.node(Domain::Electric), net.node(Domain::Electric), net.node(Domain::Electric));
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(600.0)));
    let switch = net.add(Switch::new(pos, coil));
    let relay = net.add(Relay::automotive([coil, Node::REFERENCE, pos, load]));
    net.add(Resistor::new(load, Node::REFERENCE, Ohms::new(1.0)));
    net.get_mut(switch).unwrap().closed = true;
    let mut closed_at = None;
    for k in 1..=240 {
        net.step(dt).unwrap();
        if k == 1 {
            let i = net.get(relay).unwrap().coil_current().value();
            assert!(close(i, 0.124_166_3, 1e-4), "coil after one step {i} A");
        }
        if closed_at.is_none() && net.get(relay).unwrap().closed() {
            closed_at = Some(k);
        }
    }
    assert_eq!(closed_at, Some(2), "the contact closes at the second step's end, the first after 7.89 ms");
    let r = net.get(relay).unwrap();
    assert!(close(r.contact_current().value(), 12.530_6, 1e-4), "load {} A", r.contact_current().value());
    assert!(close(r.coil_current().value(), 0.148_155, 1e-4), "coil {} A", r.coil_current().value());
    net.get_mut(switch).unwrap().closed = false;
    for _ in 0..3 {
        net.step(dt).unwrap();
    }
    assert!(!net.get(relay).unwrap().closed(), "released");
}

/// A lamp behind a rectifier on a 10 A blade fuse and a switch, switched every three steps at 240 Hz. Every solve
/// must converge, closing within 12 Newton iterations and opening within 4. Without junction limiting the closed
/// circuit never converged (40 iterations, the residual 1e10 times its tolerance, cycling), and the node left
/// floating when it opened came down by only `n V_T` an iteration (27 iterations); a 10,000-node harness of such
/// circuits failed to converge on 83 % of its steps (core stress gate, scene C).
#[test]
fn a_switched_diode_and_lamp_converge_every_step() {
    let dt = Seconds::new(1.0 / 240.0);
    let mut net = Network::<f64>::default();
    let [pos, f, s, m, d] = [(); 5].map(|()| net.node(Domain::Electric));
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.004), Coulombs::from_amp_hours(200.0)));
    net.add(Fuse::blade(pos, f, Amps::new(10.0)));
    let switch = net.add(Switch::new(f, s));
    net.add(Resistor::new(s, m, Ohms::new(0.05)));
    let diode = net.add(Diode::rectifier(m, d));
    net.add(Lamp::new(d, Node::REFERENCE, Volts::new(12.0), Watts::new(21.0)));
    for n in 0..12 {
        if n % 3 == 0 {
            let sw = net.get_mut(switch).unwrap();
            sw.closed = !sw.closed;
        }
        let closed = net.get(switch).unwrap().closed;
        let r = net.step(dt).unwrap();
        let most = if closed { 12 } else { 4 };
        assert!(r.converged && r.iterations <= most, "step {n} (closed {closed}): {} iterations, {r:?}", r.iterations);
        let drop = net.get(diode).unwrap().voltage().value();
        assert!(!closed || (0.8..1.0).contains(&drop), "step {n}: the diode drops {drop} V");
    }
}

/// A lamp behind a rectifier, its switch closed: the diode comes on from off. Climbing by `pnjlim`'s logarithm alone
/// it rose about 0.2 V an iteration, and a line search on the residual at the unlimited potentials (where the
/// junction sits volts up its tangent) backed each step off to a thirty-second: 10 or 11 iterations each time such a
/// switch closed in scene C's harness (core stress gate, round 6). A junction coming on now goes to its critical
/// voltage, and a step it limited is taken whole, as SPICE does (Nagel 1975, section 4.4): each closing converges
/// within 6 iterations, with the diode at its 0.8 V to 1.0 V forward drop.
#[test]
fn a_rectifier_switched_on_converges_in_a_few_iterations() {
    let dt = Seconds::new(1.0 / 240.0);
    let mut net = Network::<f64>::default();
    let [pos, f, s, m, d] = [(); 5].map(|()| net.node(Domain::Electric));
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.004), Coulombs::from_amp_hours(200.0)));
    net.add(Fuse::blade(pos, f, Amps::new(10.0)));
    let switch = net.add(Switch::new(f, s));
    net.add(Resistor::new(s, m, Ohms::new(0.05)));
    let diode = net.add(Diode::rectifier(m, d));
    net.add(Lamp::new(d, Node::REFERENCE, Volts::new(12.0), Watts::new(21.0)));
    let mut closings = Vec::new();
    for n in 0..24 {
        if n % 4 == 0 {
            let sw = net.get_mut(switch).unwrap();
            sw.closed = !sw.closed;
        }
        let r = net.step(dt).unwrap();
        if n % 8 == 0 {
            closings.push(r.iterations);
            let drop = net.get(diode).unwrap().voltage().value();
            assert!(r.converged && (0.8..1.0).contains(&drop), "step {n}: {r:?}, the diode drops {drop} V");
        }
    }
    assert!(closings.iter().all(|&i| i <= 6), "iterations at each closing: {closings:?}");
}

/// Issue #45, reduced from fuzz seed 100666 to its 13 elements. A loop of 26 cells through a lamp and the coil of
/// a relay pulls the relay in on the third step; its contact joins a floating node to a string of 47 cells that hangs,
/// floating, from a string of 23 cells through a rectifier. When the contact closes the string's diode must come
/// from where it stood to about 0.3 V forward. Each line-search trial limited the junction from the trial before
/// it, and two points followed each other for all 40 iterations; every step must converge.
#[test]
fn a_string_floating_behind_a_diode_converges_when_a_relay_joins_it() {
    let mut net = Network::<f64>::default();
    let [a, b, c, d, e, f, g, h, k, m, p, q, r] = [(); 13].map(|()| net.node(Domain::Electric));
    let gnd = Node::REFERENCE;
    let ah = Coulombs::from_amp_hours;
    // The relay's loop: ground, 1 mΩ, a fuse, 4.7 µΩ, the lamp, 2 and 24 cells, the coil, a fuse, ground.
    net.add(Resistor::new(gnd, b, Ohms::new(1.057e-3)));
    net.add(Fuse::blade(c, b, Amps::new(64.9)));
    net.add(Resistor::new(c, d, Ohms::new(4.718e-6)));
    net.add(Lamp::new(d, e, Volts::new(12.0), Watts::new(83.3)));
    net.add(Battery::lead_acid(e, f, 2, Ohms::new(2.642e-4), ah(1.46)));
    net.add(Battery::lead_acid(f, g, 24, Ohms::new(2.064e-3), ah(45.7)));
    net.add(Relay::automotive([g, h, k, m]));
    net.add(Fuse::blade(gnd, h, Amps::new(50.4)));
    // The floating string: ground, two fuses, 23 cells, the rectifier, 47 cells, the relay's contact (k to m).
    net.add(Fuse::blade(p, gnd, Amps::new(77.7)));
    net.add(Fuse::blade(q, p, Amps::new(41.3)));
    net.add(Battery::lead_acid(q, r, 23, Ohms::new(0.0566), ah(193.3)));
    net.add(Diode::rectifier(r, a));
    net.add(Battery::lead_acid(m, a, 47, Ohms::new(0.156), ah(335.5)));
    for step in 0..10 {
        let report = net.step(Seconds::new(1.0 / 240.0)).unwrap();
        assert!(report.converged, "step {step}: {report:?}");
    }
}

/// A 55 W, 12 V lamp switched onto a steady 12 V warms as its heat balance says: `C dT/dt = V²/R(T) − K (T⁴ − T₀⁴)`
/// with `R(T) = R_hot (T / 2700 K)^1.2`, `K = P / (2700⁴ − T₀⁴)` and `C = 4 K 2700³ τ` (module notes), integrated
/// here independently by classical Runge-Kutta in 0.1 ms steps. Its temperature must follow within 0.5 % through
/// the switch-on (5, 20 and 50 ms) and settle at the balance, 2,700 K, within 0.1 % after a second.
#[test]
fn a_lamp_warms_up_as_its_heat_balance_says() {
    use kn_net_core::{Ctx, Element};
    let (volts, power, hot, room, tau, exponent) = (12.0, 55.0, 2700.0, 293.15, 0.05, 1.2);
    let r_hot = volts * volts / power;
    let k = power / (hot * hot * hot * hot - room * room * room * room);
    let c = 4.0 * k * hot * hot * hot * tau;
    let rate = |t: f64| {
        let r = r_hot * libm::pow(t / hot, exponent);
        (volts * volts / r - k * (t * t * t * t - room * room * room * room)) / c
    };
    let node = Network::<f64>::default().node(Domain::Electric);
    let mut lamp = Lamp::new(node, Node::REFERENCE, Volts::new(volts), Watts::new(power));
    let ctx = Ctx { dt: DT, omega: RadiansPerSecond::new(0.0) };
    let mut reference = room;
    let h = 1e-4;
    let mut time = 0.0;
    for step in 1..=60 {
        lamp.commit(&ctx, &[volts, 0.0]);
        let end = f64::from(step) * DT.value();
        while time < end - 1e-12 {
            let dt = (end - time).min(h);
            let k1 = rate(reference);
            let k2 = rate(reference + 0.5 * dt * k1);
            let k3 = rate(reference + 0.5 * dt * k2);
            let k4 = rate(reference + dt * k3);
            reference += dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            time += dt;
        }
        let got = lamp.filament().value();
        let tolerance = if step == 60 { 0.001 } else { 0.005 };
        assert!(close(got, reference, tolerance), "after {end:.4} s: filament {got} K, its balance {reference} K");
    }
    assert!(close(lamp.filament().value(), hot, 0.001));
}

/// Reduced from fuzz seed 200014 to its 4 elements, none on the reference: 48 cells (3.7 mΩ) across a 12 V lamp,
/// and a switch from the lamp to a rectifier floating beyond it, closed for a step and then opened. Every step must
/// converge. Carrying the linear elements' flows from each solve's first point, the lamp's hundreds of amperes there
/// left a rounding as large as the answer's residual, which the floating nodes' gigohm paths turned into steps far
/// past their tolerance: the step the switch opened ran out its 100 iterations within its residual tolerance.
#[test]
fn a_floating_circuit_with_a_lamp_across_its_cells_converges_every_step() {
    let mut net = Network::<f64>::default();
    let [lamp, beyond, end, plus, minus] = [(); 5].map(|()| net.node(Domain::Electric));
    let switch = net.add(Switch::new(lamp, beyond));
    net.add(Diode::rectifier(beyond, end));
    // The values as drawn: the failure hangs on their rounding, and rounder ones converge.
    let (ohms, amp_hours, watts) = (0.003_728_896_530_743_875, 1.397_782_776_685_586_1, 43.649_977_967_354_13);
    net.add(Battery::lead_acid(plus, minus, 48, Ohms::new(ohms), Coulombs::from_amp_hours(amp_hours)));
    net.add(Lamp::new(lamp, plus, Volts::new(12.0), Watts::new(watts)));
    for step in 0..10 {
        net.get_mut(switch).unwrap().closed = step == 0;
        let report = net.step(Seconds::new(1.0 / 240.0)).unwrap();
        assert!(report.converged, "step {step}: {report:?}");
    }
}

/// An element whose conductance is not a number (a fault upstream of it): its part's matrix has a pivot that is not
/// finite and cannot be factorised.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Broken([Node; 1]);

impl kn_net_core::Element<f64> for Broken {
    fn terminals(&self) -> &[Node] {
        &self.0
    }

    fn eval(&self, _: &kn_net_core::Ctx, _: &[f64], _: &mut [f64], jac: &mut [f64]) {
        if let Some(g) = jac.first_mut() {
            *g = f64::NAN;
        }
    }
}

/// A part of a network that cannot be factorised does not stop the others (the round 10a review, finding 5): a
/// 12 V battery through 1 Ω beside a broken part solves to its current, and the network reports the step
/// unconverged rather than failing it whole. The singular part's error was returned for the whole network before
/// any part's lines or potentials were kept.
#[test]
fn a_part_that_cannot_be_factorised_does_not_stop_the_others() {
    let mut net = Network::<f64>::default();
    let pos = net.node(Domain::Electric);
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
    let load = net.add(Resistor::new(pos, Node::REFERENCE, Ohms::new(1.0)));
    let lone = net.node(Domain::Electric);
    net.add(Broken([lone]));
    let report = net.step(DT).expect("one singular part failed the whole network");
    assert!(!report.converged, "a singular part was reported converged");
    let i = net.get(load).unwrap().current().value();
    assert!(close(i, 12.72 / 1.01, 0.01), "the healthy part's load drew {i} A");
}

/// A conductance that is not a number unless the step is shorter than a 2,048th of `DT`: Newton's method fails at
/// every short step longer than that and succeeds at the shortest.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Fussy([Node; 2]);

impl kn_net_core::Element<f64> for Fussy {
    fn terminals(&self) -> &[Node] {
        &self.0
    }

    fn eval(&self, ctx: &kn_net_core::Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let g = if ctx.dt.value() <= DT.value() / 2048.0 { 1.0 } else { f64::NAN };
        kn_net_core::stamp::between(flows, jac, 2, (0, 1), g * (v[0] - v[1]), g);
    }

    fn nonlinear(&self) -> bool {
        true
    }
}

/// Short steps have a budget (the round 10a review, finding 6): a part that fails at every step longer than a
/// 2,048th of the whole would take some 4,000 Newton solves alternating between failing and succeeding at the
/// shortest, a stalled frame; it gives up within its budget and the step is reported unconverged. LV-11's cap: stepped at
/// 60 Hz, as at LOD1, a frame of it costs its solve and its commit at most a whole step's hundred iterations and 64 short
/// steps' thirty each, and none ever converges.
#[test]
fn a_part_that_folds_at_every_step_gives_up_within_its_budget() {
    let mut net = Network::<f64>::default();
    let pos = net.node(Domain::Electric);
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
    net.add(Fussy([pos, Node::REFERENCE]));
    let report = net.step(DT).unwrap();
    assert!(!report.converged, "a part that converged only at the shortest step was reported converged");
    assert!(report.gave_up > 0, "its short steps did not give up");
    assert!(report.substeps <= 64, "{} short steps", report.substeps);
    for _ in 0..10 {
        let frame = net.step(Seconds::new(1.0 / 60.0)).unwrap();
        assert!(!frame.converged && frame.gave_up > 0, "reported converged");
        assert!(frame.iterations <= 2 * (100 + 64 * 30), "{} iterations in a frame", frame.iterations);
    }
}

/// A 400 V battery (200 lead-acid cells, 1 mΩ) through a closed switch (1 mΩ) into a 1 kΩ load: every ampere the
/// battery gives reaches the load, to under a microamp, far below the 30 mA a residual-current device trips at. An
/// electric node's numerical shunt to the reference, in its equations, was GMIN and 1e-10 of its diagonal: 2e-7 S on
/// each node beside a closed contact, 127 µA lost here at 400 V, and dozens of such nodes behind one RCD add to its
/// trip band (the round 12 review, risk 7). Its share of the diagonal is now 1e-13, still above the factorisation's
/// rounding.
#[test]
fn the_numerical_leak_is_far_below_any_protection() {
    let mut net = Network::<f64>::default();
    let [pos, s] = [(); 2].map(|()| net.node(Domain::Electric));
    let battery =
        net.add(Battery::lead_acid(pos, Node::REFERENCE, 200, Ohms::new(1e-3), Coulombs::from_amp_hours(100.0)));
    let switch = net.add(Switch::new(pos, s));
    net.get_mut(switch).unwrap().closed = true;
    let load = net.add(Resistor::new(s, Node::REFERENCE, Ohms::new(1_000.0)));
    let r = net.step(DT).unwrap();
    assert!(r.converged);
    let (given, used) = (net.get(battery).unwrap().current().value(), net.get(load).unwrap().current().value());
    assert!(used.abs() > 0.3, "the load draws {used} A");
    assert!((given.abs() - used.abs()).abs() < 1e-6, "the battery gives {given} A, the load takes {used} A");
}

/// A resistor's value changed in place (an insulation ageing): 12 V across 1 kΩ passes 12 mA, then across 100 Ω
/// 120 mA, with no new element; a value that is not positive is ignored.
#[test]
fn a_resistor_changed_in_place_carries_its_new_current() {
    let mut net = Network::<f64>::default();
    let pos = net.node(Domain::Electric);
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(1e-6), Coulombs::from_amp_hours(60.0)));
    let leak = net.add(Resistor::new(pos, Node::REFERENCE, Ohms::new(1000.0)));
    net.step(DT).unwrap();
    let volts = net.get(leak).unwrap().voltage().value();
    assert!(close(net.get(leak).unwrap().current().value(), volts / 1000.0, 1e-9));
    net.get_mut(leak).unwrap().set_resistance(Ohms::new(100.0));
    net.get_mut(leak).unwrap().set_resistance(Ohms::new(-1.0));
    net.step(DT).unwrap();
    let volts = net.get(leak).unwrap().voltage().value();
    assert!(close(net.get(leak).unwrap().current().value(), volts / 100.0, 1e-9));
    assert!((net.get(leak).unwrap().resistance().value() - 100.0).abs() < 1e-12);
}

/// A 5 A blade on a short behind 0.5 Ω: at 12 V it opens and that is all. At 400 V, a battery car's, the arc over its melted element stands at
/// some 32 V and passes `(400 − 32) / (0.5 + 0.02)` = 708 A, 22 kW in its holder, until the supply itself opens. A cartridge made for 250 V burns
/// on there too, and one of 500 V goes out.
#[test]
fn a_cars_fuse_burns_on_behind_four_hundred_volts() {
    let run = |cells: u8, fuse: fn(Node, Node) -> Fuse| {
        let mut net = Network::<f64>::default();
        let (pos, a) = (net.node(Domain::Electric), net.node(Domain::Electric));
        let charge = Coulombs::from_amp_hours(600.0);
        let battery = net.add(Battery::lead_acid(pos, Node::REFERENCE, cells, Ohms::new(0.25), charge));
        let fuse = net.add(fuse(pos, a));
        let load = net.add(Resistor::new(a, Node::REFERENCE, Ohms::new(0.25)));
        for _ in 0..180 {
            net.step(DT).unwrap();
        }
        let (burning, heat) = net.get(fuse).unwrap().arcing();
        assert!(net.get(fuse).unwrap().blown());
        let emf = net.get(battery).unwrap().emf().value();
        (burning, heat.value(), net.get(load).unwrap().current().value(), emf)
    };
    let blade = |a, b| Fuse::blade(a, b, Amps::new(5.0));
    let (burning, _, left, _) = run(6, blade);
    assert!(!burning && left.abs() < 1e-9, "{left}");
    let (burning, heat, left, emf) = run(189, blade);
    println!("{left:.0} A, {heat:.0} J");
    assert!(burning && close(left, (emf - 32.0) / 0.52, 1e-3) && heat > 5e4, "{left} {heat}");
    let cartridge = |a, b| Fuse::cartridge(a, b, Amps::new(16.0));
    assert!(run(189, cartridge).0);
    let long = |a, b| {
        let mut f = Fuse::cartridge(a, b, Amps::new(16.0));
        f.holds = Volts::new(500.0);
        f
    };
    assert!(!run(189, long).0);
}

/// The step a blade melts behind 400 V, and every step it burns on: what its arc passes is what the load beyond it draws, though a line of a
/// battery, a fuse and a load is solved from its leaves, and only what bends is gone back to.
#[test]
fn an_arc_passes_no_more_than_it_is_given_from_the_step_it_strikes() {
    let mut net = Network::<f64>::default();
    let (pos, a) = (net.node(Domain::Electric), net.node(Domain::Electric));
    let charge = Coulombs::from_amp_hours(600.0);
    net.add(Battery::lead_acid(pos, Node::REFERENCE, 189, Ohms::new(0.25), charge));
    let fuse = net.add(Fuse::blade(pos, a, Amps::new(5.0)));
    let load = net.add(Resistor::new(a, Node::REFERENCE, Ohms::new(0.25)));
    let mut burnt = 0;
    for _ in 0..60 {
        assert!(net.step(DT).unwrap().converged);
        let (through, beyond) = (net.get(fuse).unwrap().current().value(), net.get(load).unwrap().current().value());
        assert!(close(through, beyond, 1e-6), "{through} A in, {beyond} A out");
        burnt += i32::from(net.get(fuse).unwrap().arcing().0);
    }
    assert!(burnt > 30 && net.radial_solves().0 > 50, "{burnt} {:?}", net.radial_solves());
}
