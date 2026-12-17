//! What machines on the network cost a step (plan 1.16, part 9; `docs/decisions.md` §201): M2's ten thousand
//! induction motors on their shafts, and the network's side of M3's twenty sets, their sources on one bus. Printed,
//! not gated: the scenes and their budgets are 1.19's, on the stress bench.

use std::hint::black_box;
use std::time::Instant;

use kn_math::Complex;
use kn_units::{Henries, Ohms, Radians, RadiansPerSecond, Volts, Watts};

use crate::motor_tests::{AC04, DT, OMEGA, PHASE, rate};
use crate::{InductionMotor, Load, Source};
use kn_net_core::{Domain, Handle, Network, Node, PortDrive, PortMotion};

const INERTIA: f64 = 0.12;

fn fan(omega: f64) -> f64 {
    let full = rate(0.028).value();
    82.367 * (omega / full) * (omega / full)
}

/// `feeders` motor control centres, each a 400 V source behind 5 mΩ and 20 µH feeding `per` of AC-04's motors in
/// star, each on its own fan.
fn centres(feeders: usize, per: usize) -> (Network<Complex>, Vec<Handle<InductionMotor>>) {
    let mut net = Network::<Complex>::default();
    let mut motors = Vec::with_capacity(feeders * per);
    for _ in 0..feeders {
        let [a, b, c] = [0; 3].map(|_| net.node(Domain::Electric));
        net.add(Source::balanced(
            [a, b, c, Node::REFERENCE],
            Volts::new(PHASE),
            0.0,
            Ohms::new(5e-3),
            Henries::new(20e-6),
        ));
        for _ in 0..per {
            let n = net.node(Domain::Electric);
            motors.push(net.add(InductionMotor::star([a, b, c, n], AC04)));
        }
    }
    net.set_frequency(RadiansPerSecond::new(OMEGA));
    (net, motors)
}

/// The coupled step for every motor: their motions, the solve, each shaft on its port's line, their mean motions,
/// the commit. Returns the seconds the solve took and the commit took.
fn step(net: &mut Network<Complex>, motors: &[Handle<InductionMotor>], omega: &mut [f64]) -> (f64, f64) {
    let turning = |w: f64| PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(w) };
    for (&m, &w) in motors.iter().zip(omega.iter()) {
        net.set_motion(m, turning(w));
    }
    let start = Instant::now();
    if net.solve(DT).is_err() {
        return (0.0, 0.0);
    }
    let solve = start.elapsed().as_secs_f64();
    let h = DT.value();
    for (&m, w) in motors.iter().zip(omega.iter_mut()) {
        let (torque, damping) = match net.drive(m) {
            Some(PortDrive::Torque { torque, damping }) => (torque.value(), damping.value()),
            _ => (0.0, 0.0),
        };
        let next = (INERTIA * *w + h * (torque - fan(*w))) / (INERTIA + h * damping);
        net.set_motion(m, turning(0.5 * (*w + next)));
        *w = next;
    }
    let start = Instant::now();
    net.commit();
    (solve, start.elapsed().as_secs_f64())
}

/// M2: 10,000 motors on 100 centres of 100, one second from a little off their running speed. Its budget
/// (`machines.md` §8) is 1.8 ms a frame of four steps for all of them: 45 ns a motor-step of wall time, 180 ns of
/// one core's on four.
#[test]
fn m2_ten_thousand_motors_a_step() {
    let threads = std::thread::available_parallelism().map_or(1, std::num::NonZero::get);
    for (feeders, per) in [(10, 100), (100, 100)] {
        let (mut net, motors) = centres(feeders, per);
        let mut omega = vec![rate(0.04).value(); motors.len()];
        let count = motors.len();
        let mut times = Vec::new();
        let (mut solve, mut commit) = (0.0, 0.0);
        for _ in 0..240 {
            let start = Instant::now();
            let (s, c) = step(&mut net, &motors, &mut omega);
            times.push(start.elapsed().as_secs_f64());
            solve += s;
            commit += c;
        }
        let total: f64 = times.iter().sum();
        black_box(&net);
        let s = 1.0 - omega.first().copied().unwrap_or(0.0) / (OMEGA / 2.0);
        let settle = omega.iter().all(|&w| (w - omega.first().copied().unwrap_or(0.0)).abs() < 1e-9);
        times.sort_by(f64::total_cmp);
        let median = times.get(times.len() / 2).copied().unwrap_or(0.0);
        let worst = times.last().copied().unwrap_or(0.0);
        let per_motor = median / f64::from(u32::try_from(count).unwrap_or(u32::MAX)) * 1e9;
        println!(
            "M2 {count} motors on {feeders} centres, {threads} threads: median step {:.3} ms, worst {:.3} ms, \
             {per_motor:.0} ns a motor-step of wall time (budget 45); the solve {:.0} % of it, the commit {:.0} %; \
             the motors alike: {settle}, at slip {s:.4}",
            median * 1e3,
            worst * 1e3,
            solve / total * 1e2,
            commit / total * 1e2,
        );
        assert!(s > 0.0 && s < 0.1, "the motors run at slip {s}");
    }
}

/// M3's network side: twenty sets' sources on one 400 V bus with their load, each source's EMF set every step as its
/// machine would set it. The machines' own side is `kn-electric-machine`'s cost test.
#[test]
fn m3_twenty_sources_a_step() {
    let mut net = Network::<Complex>::default();
    let [a, b, c] = [0; 3].map(|_| net.node(Domain::Electric));
    let sources: Vec<Handle<Source>> = (0..20)
        .map(|k| {
            let angle = 0.01 * f64::from(k);
            net.add(Source::balanced(
                [a, b, c, Node::REFERENCE],
                Volts::new(PHASE * 1.1),
                angle,
                Ohms::new(0.03),
                Henries::new(0.4e-3),
            ))
        })
        .collect();
    net.add(Load::star([a, b, c, Node::REFERENCE], [Watts::new(1e6); 3], 0.8, Volts::new(PHASE), OMEGA));
    net.set_frequency(RadiansPerSecond::new(OMEGA));
    let n = 2400_u32;
    let start = Instant::now();
    for i in 0..n {
        for (k, &s) in sources.iter().enumerate() {
            let angle = 0.01 * f64::from(u32::try_from(k).unwrap_or(0)) + 1e-4 * f64::from(i % 50);
            if let Some(src) = net.get_mut(s) {
                src.set_balanced(Volts::new(PHASE * 1.1), angle);
            }
        }
        if net.step(DT).is_err() {
            break;
        }
        black_box(sources.iter().filter_map(|&s| net.get(s)).map(|s| s.currents()[0].value()).sum::<f64>());
    }
    let per_set = start.elapsed().as_secs_f64() / f64::from(n) / 20.0 * 1e9;
    println!(
        "M3 network: 20 sources on one bus, {per_set:.0} ns a set-step of wall time (budget 5,000 with the machine)"
    );
}
