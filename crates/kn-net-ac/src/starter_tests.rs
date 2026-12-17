//! Starting a motor: star–delta (AC-05), a soft starter (AC-06), a VFD (AC-07), and single-phasing while running until
//! the overload relay trips (EM-02).

use kn_math::Complex;
use kn_units::{Amps, Radians, RadiansPerSecond};

use crate::motor_tests::{AC04, DT, OMEGA, PHASE, bus, close, rate};
use crate::{CLASS_10, Contactor, InductionMotor};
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
