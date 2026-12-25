//! Starting a motor: star–delta (AC-05), a soft starter (AC-06), a VFD (AC-07), and single-phasing while running until
//! the overload relay trips (EM-02).

use kn_math::Complex;
use kn_units::{Amps, Radians, RadiansPerSecond, Seconds};

use crate::motor_tests::{AC04, DT, OMEGA, PHASE, bus, close, rate};
use crate::{CLASS_10, Contactor, InductionMotor, SoftStarter};
use kn_net_core::{Domain, Handle, Network, PortDrive, PortMotion};

/// The rotor and fan's inertia, kg·m² (an estimate for a 15 kW four-pole motor and its load).
const INERTIA: f64 = 0.12;

/// A fan's load: `τ = 82.367 (ω / ω_fl)²`, which meets AC-04's motor at its full-load point (`s` = 0.028).
fn fan(omega: f64) -> f64 {
    let full = rate(0.028).value();
    82.367 * (omega / full) * (omega / full)
}

/// One coupled step of a motor on a shaft of [`INERTIA`] under `load`, as the multibody solver takes it: the port's
/// line from the solve, the shaft stepped implicitly on it, then the network committed at the step's mean rate.
fn spin(net: &mut Network<Complex>, m: Handle<InductionMotor>, omega: &mut f64, load: fn(f64) -> f64) {
    let turning = |w: f64| PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(w) };
    net.set_motion(m, turning(*omega));
    net.solve(DT).unwrap();
    let (torque, damping) = match net.drive(m) {
        Some(PortDrive::Torque { torque, damping }) => (torque.value(), damping.value()),
        _ => (0.0, 0.0),
    };
    let h = DT.value();
    let next = (INERTIA * *omega + h * (torque - load(*omega))) / (INERTIA + h * damping);
    net.set_motion(m, turning(0.5 * (*omega + next)));
    net.commit();
    *omega = next;
}

/// AC-05 (Hughes & Drury §7.4; Chapman §7.7): AC-04's motor wound for 400 V in delta (each winding three times the
/// star-equivalent impedance), started in star through a main and a star contactor. At standstill the line current and
/// torque are a third of DOL's, 42.93 A and 29.84 N·m. At `s` = 0.20 the star contactor opens, and 50 ms later (an
/// open transition's dead time) the delta contactor closes; the motor then settles on a fan at AC-04's full-load
/// point, 22.05 A and 82.37 N·m at `s` = 0.028. Tolerance 0.5 %.
#[test]
fn ac05_star_delta_starts_at_a_third_and_runs_at_full_load() {
    let mut b = bus(PHASE, OMEGA);
    let [l1, l2, l3] = b.lines;
    let node = |n: &mut Network<Complex>| n.node(Domain::Electric);
    let (u1, v1, w1) = (node(&mut b.net), node(&mut b.net), node(&mut b.net));
    let (u2, v2, w2, star) = (node(&mut b.net), node(&mut b.net), node(&mut b.net), node(&mut b.net));
    let m = b.net.add(InductionMotor::new([u1, v1, w1, u2, v2, w2], AC04.delta_from_star()));
    let main = b.net.add(Contactor::new([l1, l2, l3, u1, v1, w1]));
    let star_k = b.net.add(Contactor::new([u2, v2, w2, star, star, star]));
    let delta = b.net.add(Contactor::new([u2, v2, w2, v1, w1, u1]));
    b.net.get_mut(star_k).unwrap().close();
    b.net.get_mut(main).unwrap().close();
    let mut omega = 0.0;
    spin(&mut b.net, m, &mut omega, fan);
    let i = b.net.get(main).unwrap().currents()[0].value();
    let tau = b.net.get(m).unwrap().torque().value();
    assert!(close(i, 128.789 / 3.0, 0.005), "star: {i} A");
    assert!(close(tau, 89.507 / 3.0, 0.005), "star: {tau} N·m");
    let mut t = 0.0;
    while omega < rate(0.20).value() && t < 10.0 {
        spin(&mut b.net, m, &mut omega, fan);
        t += DT.value();
    }
    assert!(t < 10.0, "never reached s = 0.2 in star");
    b.net.get_mut(star_k).unwrap().open();
    for _ in 0..12 {
        spin(&mut b.net, m, &mut omega, fan);
    }
    b.net.get_mut(delta).unwrap().close();
    for _ in 0..2_400 {
        spin(&mut b.net, m, &mut omega, fan);
    }
    let i = b.net.get(main).unwrap().currents()[0].value();
    let motor = b.net.get(m).unwrap();
    let tau = motor.torque().value();
    assert!(close(motor.slip(), 0.028, 0.005), "delta: slip {}", motor.slip());
    assert!(close(i, 22.052, 0.005), "delta: {i} A");
    assert!(close(tau, 82.367, 0.005), "delta: {tau} N·m");
}

/// EM-02 running (Chapman §7.8): AC-04's motor DOL on a fan through a contactor whose class 10 relay is set to its
/// full-load current, then a phase lost. It runs on, single-phased, drawing more than its relay's pickup, and the relay
/// trips when its law says for the current it settles at, from the heat its start and run left
/// (`t = τ ln((m² − θ₀) / (m² − k²))`), within half a second for the first second's transient, and opens every pole.
#[test]
fn em02_a_motor_running_single_phased_trips_its_relay() {
    let mut b = bus(PHASE, OMEGA);
    let [l1, l2, l3] = b.lines;
    let [a, c, n] = [0; 3].map(|_| b.net.node(Domain::Electric));
    let bb = b.net.node(Domain::Electric);
    let m = b.net.add(InductionMotor::star([a, bb, c, n], AC04));
    let k = b.net.add(Contactor::new([l1, l2, l3, a, bb, c]).with_overload(Amps::new(22.05), CLASS_10));
    b.net.get_mut(k).unwrap().close();
    let mut omega = 0.0;
    for _ in 0..1_200 {
        spin(&mut b.net, m, &mut omega, fan);
    }
    assert!(!b.net.get(k).unwrap().tripped(), "tripped at full load");
    let theta = b.net.get(k).unwrap().heat() * CLASS_10.limit();
    b.net.get_mut(k).unwrap().set_pole(2, false);
    let (mut low, mut high) = (f64::MAX, 0.0_f64);
    let mut steps = 0;
    while !b.net.get(k).unwrap().tripped() && steps < 240 * 900 {
        spin(&mut b.net, m, &mut omega, fan);
        let i = b.net.get(k).unwrap().currents()[0].value() / 22.05;
        if steps > 240 {
            low = low.min(i);
            high = high.max(i);
        }
        steps += 1;
    }
    assert!(low > CLASS_10.k, "single-phased at {low} In, under the relay's pickup");
    assert!(omega > 0.5 * rate(0.0).value(), "stalled: {omega} rad/s");
    let contactor = b.net.get(k).unwrap();
    assert!(contactor.tripped() && !contactor.closed());
    let lost = f64::from(steps) * DT.value();
    assert!(high - low < 1e-3, "the current did not settle: {low}–{high} In");
    let m2 = low * low;
    let want = CLASS_10.tau.value() * libm::log((m2 - theta) / (m2 - CLASS_10.limit()));
    assert!((lost - want).abs() < 0.5, "tripped {lost} s after the loss at {low} In, law {want} s");
}

/// AC-06 (Hughes & Drury §7.4): a soft starter holding AC-04's motor at half its line voltage at standstill draws
/// half the DOL current, 64.39 A, and makes a quarter of its torque, 22.38 N·m (0.5 %); ramping from 200 V to 400 V
/// over 5 s on a fan, the motor's voltage follows the ramp within 2 % at every step, and after the bypass closes the
/// motor settles at its full-load point.
#[test]
fn ac06_soft_starter_holds_half_voltage_and_follows_its_ramp() {
    let mut b = bus(PHASE, OMEGA);
    let [l1, l2, l3] = b.lines;
    let [a, bb, c, n] = [0; 4].map(|_| b.net.node(Domain::Electric));
    let m = b.net.add(InductionMotor::star([a, bb, c, n], AC04));
    let held = b.net.add(SoftStarter::new([l1, l2, l3, a, bb, c], 0.5, Seconds::new(1e9)));
    b.net.get_mut(held).unwrap().start();
    let still = RadiansPerSecond::ZERO;
    for _ in 0..3 {
        b.net.set_motion(m, PortMotion::Turning { angle: Radians::ZERO, rate: still });
        b.net.step(DT).unwrap();
    }
    let s = b.net.get(held).unwrap();
    let (i, tau) = (s.currents()[0].value(), b.net.get(m).unwrap().torque().value());
    assert!(close(s.ratio(), 0.5, 1e-3), "the motor sees {} of the line", s.ratio());
    assert!(close(i, 128.789 / 2.0, 0.005), "{i} A");
    assert!(close(tau, 89.507 / 4.0, 0.005), "{tau} N·m");

    let mut b = bus(PHASE, OMEGA);
    let [l1, l2, l3] = b.lines;
    let [a, bb, c, n] = [0; 4].map(|_| b.net.node(Domain::Electric));
    let m = b.net.add(InductionMotor::star([a, bb, c, n], AC04));
    let ramp = b.net.add(SoftStarter::new([l1, l2, l3, a, bb, c], 0.5, Seconds::new(5.0)));
    b.net.get_mut(ramp).unwrap().start();
    let mut omega = 0.0;
    spin(&mut b.net, m, &mut omega, fan);
    let mut asked = b.net.get(ramp).unwrap().alpha();
    let mut worst = 0.0_f64;
    for _ in 0..1_200 {
        spin(&mut b.net, m, &mut omega, fan);
        let s = b.net.get(ramp).unwrap();
        if !s.bypassed() {
            worst = worst.max((s.ratio() - asked).abs() / asked);
        }
        asked = s.alpha();
    }
    assert!(worst < 0.02, "the motor's voltage strayed {worst} from the ramp");
    assert!(b.net.get(ramp).unwrap().bypassed(), "not bypassed after the ramp");
    for _ in 0..2_400 {
        spin(&mut b.net, m, &mut omega, fan);
    }
    let motor = b.net.get(m).unwrap();
    assert!(close(motor.slip(), 0.028, 0.005), "slip {}", motor.slip());
}

/// AC-07 (Hughes & Drury §8.2; Fitzgerald et al. §11.3): AC-04's motor on a VFD's output at 25 Hz and 200 V (constant
/// `V/f`, no boost), loaded to 708 rpm (`s` = 0.056): its reactances halve with the frequency, and it draws 21.42 A
/// for 77.71 N·m and 5.761 kW, a little under 50 Hz's torque for the same 42 rpm of slip because `I R₁` is not
/// compensated. Tolerance 1 %.
#[test]
fn ac07_vfd_at_25_hz_and_200_v() {
    let omega = 2.0 * core::f64::consts::PI * 25.0;
    let mut b = bus(200.0 / libm::sqrt(3.0), omega);
    let [x, y, z] = b.lines;
    let n = b.net.node(Domain::Electric);
    let m = b.net.add(InductionMotor::star([x, y, z, n], AC04));
    let shaft = 708.0 * 2.0 * core::f64::consts::PI / 60.0;
    b.net.set_motion(m, PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(shaft) });
    b.net.step(DT).unwrap();
    let motor = b.net.get(m).unwrap();
    let (i, tau) = (motor.currents()[0].value(), motor.torque().value());
    assert!(close(motor.slip(), 0.056, 1e-9), "slip {}", motor.slip());
    assert!(close(i, 21.419, 0.01), "{i} A");
    assert!(close(tau, 77.708, 0.01), "{tau} N·m");
    assert!(close(tau * shaft, 5_761.4, 0.01), "{} W", tau * shaft);
}

/// A soft starter's kick and its soft stop. A load that takes 45 N·m to break away holds AC-04's motor still on the 22.4 N·m
/// of half voltage, and until the ramp from there reaches `√(45 / 89.5)` = 0.709 of the line, 2.1 s; four tenths of a second at
/// 0.9 of it, 72.5 N·m, breaks it away at once. Stopped soft, the motor's voltage comes down over 3 s, not in a step.
#[test]
fn a_kick_breaks_a_stuck_load_away_and_a_soft_stop_lets_it_down() {
    let run = |kick: bool| {
        let mut b = bus(PHASE, OMEGA);
        let [l1, l2, l3] = b.lines;
        let [a, bb, c, n] = [0; 4].map(|_| b.net.node(Domain::Electric));
        let m = b.net.add(InductionMotor::star([a, bb, c, n], AC04));
        let made = SoftStarter::new([l1, l2, l3, a, bb, c], 0.5, Seconds::new(5.0)).with_soft_stop(Seconds::new(3.0));
        let s = b.net.add(if kick { made.with_kick(0.9, Seconds::new(0.4)) } else { made });
        b.net.get_mut(s).unwrap().start();
        let mut omega = 0.0;
        let mut moved = None;
        for k in 0..(12 * 240) {
            let torque = b.net.get(m).unwrap().torque().value();
            if moved.is_none() && torque <= 45.0 {
                b.net.set_motion(m, PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::ZERO });
                b.net.step(DT).unwrap();
            } else {
                moved.get_or_insert(f64::from(k) / 240.0);
                spin(&mut b.net, m, &mut omega, fan);
            }
        }
        assert!(b.net.get(s).unwrap().bypassed());
        b.net.get_mut(s).unwrap().stop();
        let mut ratios = Vec::new();
        for _ in 0..(4 * 240) {
            spin(&mut b.net, m, &mut omega, fan);
            ratios.push(b.net.get(s).unwrap().ratio());
        }
        (moved.unwrap(), ratios, b.net.get(s).unwrap().running())
    };
    let ((with, ratios, on), (without, ..)) = (run(true), run(false));
    println!("moves after {with:.3} s with a kick, {without:.3} s without");
    assert!(with < 0.05 && (2.0..2.2).contains(&without));
    assert!((ratios[360] - 0.75).abs() < 0.02 && !on, "half way down: {}", ratios[360]);
    assert!(ratios[..718].windows(2).all(|w| (w[1] - w[0]).abs() < 0.02), "no step on the way down");
}

/// A start broken off half a second into its 5 s ramp goes down from the 0.55 of the line's voltage it had come to, not
/// from the whole of it, and is off after the 0.3 s that a tenth of the way leaves of 3.
#[test]
fn a_start_broken_off_goes_down_from_where_it_stands() {
    let mut b = bus(PHASE, OMEGA);
    let [l1, l2, l3] = b.lines;
    let [a, bb, c, n] = [0; 4].map(|_| b.net.node(Domain::Electric));
    let m = b.net.add(InductionMotor::star([a, bb, c, n], AC04));
    let made = SoftStarter::new([l1, l2, l3, a, bb, c], 0.5, Seconds::new(5.0)).with_soft_stop(Seconds::new(3.0));
    let s = b.net.add(made);
    b.net.get_mut(s).unwrap().start();
    b.net.set_motion(m, PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::ZERO });
    for _ in 0..120 {
        b.net.step(DT).unwrap();
    }
    assert!((b.net.get(s).unwrap().alpha() - 0.55).abs() < 1e-3);
    b.net.get_mut(s).unwrap().stop();
    let mut on = 0_u32;
    while b.net.get(s).unwrap().running() {
        b.net.step(DT).unwrap();
        assert!(b.net.get(s).unwrap().alpha() < 0.551);
        on += 1;
    }
    assert!((f64::from(on) / 240.0 - 0.3).abs() < 0.02, "{on} steps");
}
