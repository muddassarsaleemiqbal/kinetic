//! Air's own machines: a vane motor, a free-piston hammer, a screw compressor and an air spring.

#![expect(clippy::as_conversions, reason = "counts of steps and blows, far under 2^53")]

use kn_net_core::{Domain, Network, Node, PortDrive, PortMotion};
use kn_units::{CubicMetersPerSecond, Meters, MetersPerSecond, Pascals, Radians, RadiansPerSecond, Watts};

use super::actuate::{AMBIENT, DT, charged, run, slopes_hold, sonic};
use super::close;
use crate::{
    AIR, ATMOSPHERE, AirHammer, AirMotor, AirMotorSpec, AirSpring, BellowsSpec, HammerSpec, LevellingValve,
    REFERENCE_DENSITY, ScrewCompressor, ScrewSpec, Walls,
};

const BAR: f64 = 1e5;

fn turning(rate: f64) -> PortMotion {
    PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(rate) }
}

/// A motor of `spec` fed at `bar` turning at `rate`: its torque, N·m, its air, L/s free, and its exhaust, °C.
fn motor(spec: AirMotorSpec, bar: f64, rate: f64) -> (f64, f64, f64) {
    let mut net = Network::<f64>::default();
    let node = net.node(Domain::Pneumatic);
    net.add(charged(node, 1e4, bar));
    let mut m = AirMotor::new([node, Node::REFERENCE], spec, AIR, AMBIENT);
    m.set_valve(1.0);
    let m = net.add(m);
    net.set_motion(m, turning(rate));
    run(&mut net, 3.0 * DT);
    let m = net.get(m).unwrap();
    let litres = 1e3 * m.flow().value() / REFERENCE_DENSITY.value();
    (m.torque().value(), litres, m.exhaust().to_celsius())
}

/// Its free speed and, where its power is most, the speed, the power and the air.
fn best(spec: AirMotorSpec, bar: f64) -> [f64; 4] {
    let (mut slow, mut fast) = (0.0, 6_000.0);
    for _ in 0..40 {
        let mid = 0.5 * (slow + fast);
        if motor(spec, bar, mid).0 > 0.0 { slow = mid } else { fast = mid }
    }
    let at = |k: usize| slow * f64::from(u32::try_from(k).unwrap()) / 60.0;
    let power = |k: usize| motor(spec, bar, at(k)).0 * at(k);
    let k = (0..60).max_by(|a, b| power(*a).total_cmp(&power(*b))).unwrap();
    [slow, at(k), power(k), motor(spec, bar, at(k)).1]
}

/// The four motors against their catalogue rows at 6.3 bar (kW and r/min at their best, starting torque, free r/min, L/s: 8 %), and
/// against its corrections for other pressures, which no constant was fitted to: within 0.08 of the 6.3 bar figure.
#[test]
fn vane_motors_run_as_their_catalogue_says() {
    let rows = [
        [0.16, 9_100.0, 0.29, 19_500.0, 4.0],
        [0.27, 9_600.0, 0.51, 21_500.0, 5.3],
        [0.39, 9_400.0, 0.76, 19_000.0, 8.1],
        [0.71, 10_000.0, 1.09, 19_000.0, 13.0],
    ];
    let rpm = 30.0 / core::f64::consts::PI;
    for (spec, [power, speed, start, free, air]) in AirMotorSpec::LZB.into_iter().zip(rows) {
        let [f, w, p, q] = best(spec, 6.3);
        let t = motor(spec, 6.3, 0.0).0;
        println!("{:.0} W at {:.0}, {t:.3} N·m, free {:.0}, {q:.1} L/s", p, w * rpm, f * rpm);
        close(p, 1e3 * power, 0.04);
        close(w * rpm, speed, 0.10);
        close(t, start, 0.03);
        close(f * rpm, free, 0.04);
        close(q, air, 0.03);
        for (bar, [kp, kw, kt, kq]) in [
            (7.0, [1.13, 1.01, 1.09, 1.11]),
            (6.0, [0.94, 0.99, 0.95, 0.96]),
            (5.0, [0.71, 0.93, 0.79, 0.77]),
            (4.0, [0.51, 0.85, 0.63, 0.61]),
            (3.0, [0.33, 0.73, 0.48, 0.44]),
        ] {
            let [_, w1, p1, q1] = best(spec, bar);
            let got = [p1 / p, w1 / w, motor(spec, bar, 0.0).0 / t, q1 / q];
            println!("  {bar} bar: {got:.2?}");
            for (g, want) in got.into_iter().zip([kp, kw, kt, kq]) {
                assert!((g - want).abs() < 0.085, "{bar} bar: {got:?}");
            }
        }
    }
}

/// Scaled to 3 kW at 3,000 r/min it gives them; it turns either way; at full power its exhaust is some 40 K under its air; and what it takes
/// from the air is the work it does. Driven back by its load it pushes harder and hands its air back.
#[test]
fn a_vane_motor_scales_turns_back_and_chills() {
    let w = 314.16;
    let spec = AirMotorSpec::of(Watts::new(3e3), RadiansPerSecond::new(w));
    let (torque, litres, exhaust) = motor(spec, 6.3, w);
    println!("{torque:.2} N·m, {litres:.0} L/s, {exhaust:.0} °C");
    close(torque * w, 3e3, 0.04);
    let work = 1e-3 * litres * REFERENCE_DENSITY.value() * AIR.specific_heat().value() * (20.0 - exhaust);
    close(work, torque * w, 1e-6);
    assert!((-30.0..-15.0).contains(&exhaust), "{exhaust}");
    let (still, ..) = motor(spec, 6.3, 0.0);
    let (back, litres, _) = motor(spec, 6.3, -0.3 * w);
    assert!(back > 1.02 * still && litres < 0.0, "{still} {back} {litres}");
    let m = |valve: f64, rate: f64| {
        let mut m = AirMotor::new([Node::REFERENCE; 2], spec, AIR, AMBIENT);
        m.set_valve(valve);
        kn_net_core::Element::<f64>::set_motion(&mut m, rate, 0.0);
        m
    };
    for (valve, rate) in [(1.0, 0.0), (0.4, 200.0), (-1.0, -300.0), (1.0, -100.0)] {
        slopes_hold("an air motor", &m(valve, rate), &[[6e5, 0.0], [2e5, 1e4]]);
    }
}

/// A paving breaker at 6 bar takes its maker's 26 L/s and strikes 1,500 times a minute, some 40 J to the shank; at 5 bar it does
/// a quarter less work; its trigger up it takes nothing.
#[test]
fn a_breaker_strikes_at_its_makers_rate() {
    let strikes = |bar: f64, held: bool| {
        let mut net = Network::<f64>::default();
        let node = net.node(Domain::Pneumatic);
        net.add(charged(node, 1e5, bar));
        let mut h = AirHammer::new(node, HammerSpec::PAVING, AIR, AMBIENT);
        h.set_trigger(held);
        let h = net.add(h);
        run(&mut net, 10.0);
        let h = net.get(h).unwrap();
        (h.total() as f64 / 10.0, h.struck().1.value(), 1e3 * h.flow().value() / REFERENCE_DENSITY.value())
    };
    let (rate, energy, litres) = strikes(6.0, true);
    println!("{rate} Hz, {energy:.1} J, {litres:.1} L/s");
    close(rate, 25.0, 0.02);
    close(litres, 26.0, 0.04);
    assert!((35.0..45.0).contains(&energy));
    let (slow, soft, _) = strikes(5.0, true);
    close(slow * soft / (rate * energy), 0.76, 0.02);
    assert_eq!(strikes(6.0, false), (0.0, 0.0, 0.0));
    let mut h = AirHammer::new(Node::REFERENCE, HammerSpec::PAVING, AIR, AMBIENT);
    h.set_trigger(true);
    slopes_hold("a breaker", &h, &[[6e5], [1e5], [0.9e5], [5e4]]);
}

/// A site compressor's air end, 5.3 m³/min at 7 bar: 25 to 29 kW at its shaft (makers put 36 kW engines, with a fan, to it); shut
/// by its regulator at 8.5 bar it delivers nothing and still takes seven tenths; high up it traps less.
#[test]
fn a_screw_compressor_delivers_and_unloads() {
    let w = 400.0;
    let free = 5.3 / 60.0;
    let spec = ScrewSpec::delivering(CubicMetersPerSecond::new(free), Pascals::from_bar(7.0), w);
    let at = |bar: f64, rate: f64, around: f64| {
        let mut net = Network::<f64>::default();
        let node = net.node(Domain::Pneumatic);
        net.add(charged(node, 1e5, bar));
        let c = net.add(ScrewCompressor::new(node, spec, AIR, (Pascals::new(around), AMBIENT)));
        net.set_motion(c, turning(rate));
        run(&mut net, 2.0 * DT);
        let c = net.get(c).unwrap();
        (60.0 * c.free_air().value(), 1e-3 * c.torque().value() * rate, c.opening())
    };
    let sea = ATMOSPHERE.value();
    let (m3, kw, _) = at(7.0, w, sea);
    println!("{m3:.2} m³/min, {kw:.1} kW; {:?}; {:?}", at(8.5, w, sea), at(5.0, w, sea));
    close(m3, 5.3, 0.02);
    assert!((24.0..29.0).contains(&kw), "{kw}");
    let (none, idle, open) = at(8.6, w, sea);
    assert!(none.abs() < 1e-12 && open.abs() < 1e-12 && (0.65..0.80).contains(&(idle / kw)), "{none} {idle} {open}");
    assert!(at(7.0, 0.5 * w, sea).0 < 0.5 * m3, "its leaks do not slow with it");
    close(at(7.0, w, 0.8 * sea).0 / m3, 0.79, 0.03);
    let mut c = ScrewCompressor::new(Node::REFERENCE, spec, AIR, (ATMOSPHERE, AMBIENT));
    kn_net_core::Element::<f64>::set_motion(&mut c, w, 0.0);
    slopes_hold("a screw compressor", &c, &[[6.9e5], [7.7e5], [8.3e5], [9e5]]);
}

/// The spring's height after `seconds` under `load` N, kept by its valve or not, starting level at `bar`, and how it was on the way.
fn stands(bar: f64, load: f64, kept: bool, seconds: f64) -> Vec<f64> {
    let mut net = Network::<f64>::default();
    let [supply, node] = [(); 2].map(|()| net.node(Domain::Pneumatic));
    net.add(charged(supply, 1e5, 8.5));
    let spring = AirSpring::new(node, BellowsSpec::TRAILER, AIR, Walls::Insulated, AMBIENT);
    let spring = net.add(spring.charged(Pascals::from_bar(bar)));
    let valve = net.add(LevellingValve::new([supply, node], sonic(5e-9), Meters::new(0.004), Meters::new(0.03)));
    let mass = load / 9.806_65;
    let (mut h, mut v) = (0.3, 0.0);
    let mut out = Vec::new();
    for _ in 0..(seconds / DT) as usize {
        net.set_motion(spring, PortMotion::Sliding { travel: Meters::new(h), rate: MetersPerSecond::new(v) });
        net.solve(kn_units::Seconds::new(DT)).unwrap();
        let Some(PortDrive::Force { force, damping }) = net.drive(spring) else { panic!("a slider") };
        // A damper beside it, a fifth of critical.
        let c = damping.value() + 0.4 * 8.0 * mass;
        v = (mass * v + DT * (force.value() - load)) / (mass + DT * c);
        h += DT * v;
        net.set_motion(spring, PortMotion::Sliding { travel: Meters::new(h), rate: MetersPerSecond::new(v) });
        if kept {
            net.get_mut(valve).unwrap().set_over(Meters::new(h - 0.3));
        }
        net.commit();
        out.push(h);
    }
    out
}

/// How often it bounces, Hz: its crossings of where it comes to.
fn bounces(heights: &[f64]) -> f64 {
    let end = *heights.last().unwrap();
    let mut crossed = heights.windows(2).enumerate().filter(|(_, w)| (w[0] - end) * (w[1] - end) < 0.0).map(|(k, _)| k);
    let (first, third) = (crossed.next().unwrap(), crossed.nth(1).unwrap());
    1.0 / ((third - first) as f64 * DT)
}

/// Empty or full, the spring bounces at 1.2 to 1.6 Hz, by hand `√(γ p A²/V − p dA/dh) / 2π √m`; loaded it sinks 80 mm, and its
/// valve brings it back up to its height within its slack in some ten seconds and lets it down again.
#[test]
fn an_air_spring_bounces_alike_empty_and_full_and_is_kept_level() {
    let spec = BellowsSpec::TRAILER;
    let mut rates = Vec::new();
    for bar in [1.5, 4.5] {
        let (p, a, v) = (bar * BAR, spec.area.value(), spec.volume.value());
        let load = p * a;
        let stiffness = AIR.gamma * (p + ATMOSPHERE.value()) * a * a / v + p * a * spec.taper;
        let hand = (stiffness * 9.806_65 / load).sqrt() / (2.0 * core::f64::consts::PI);
        let got = bounces(&stands(bar, 1.05 * load, false, 8.0));
        println!("{bar} bar: {got:.2} Hz, {hand:.2} by hand");
        close(got, hand, 0.05);
        rates.push(got);
    }
    assert!(rates[0] / rates[1] < 1.25, "{rates:?}");
    let load = 25e3;
    let sunk = stands(2.0, load, false, 6.0);
    let kept = stands(2.0, load, true, 60.0);
    let up = kept.iter().rposition(|h| (h - 0.3).abs() > 0.0055).unwrap() as f64 * DT;
    println!("sunk to {:.3} m; level after {up:.1} s", sunk.last().unwrap());
    assert!(*sunk.last().unwrap() < 0.23 && (3.0..30.0).contains(&up), "{up}");
    let down = stands(4.5, 10e3, true, 90.0);
    assert!((down.last().unwrap() - 0.3).abs() < 0.0055, "{}", down.last().unwrap());
    let mut valve = LevellingValve::new([Node::REFERENCE; 2], sonic(1.5e-8), Meters::new(0.004), Meters::new(0.03));
    for over in [-0.02, 0.0, 0.05] {
        valve.set_over(Meters::new(over));
        slopes_hold("a levelling valve", &valve, &[[8e5, 3e5], [2e5, 3e5]]);
    }
}

/// A breaker whose exhaust has iced over. What the port cannot pass stands under the piston, so with the port half
/// shut the blow has half the pressure behind it: it gives half the work, strikes about a third slower (the stroke
/// goes with the root of the push), and takes less air for doing less. Iced over altogether it stops.
#[test]
fn an_iced_exhaust_softens_and_slows_a_breaker() {
    let iced = |share: f64| {
        let mut net = Network::<f64>::default();
        let node = net.node(Domain::Pneumatic);
        net.add(charged(node, 1e5, 6.0));
        let mut h = AirHammer::new(node, HammerSpec::PAVING, AIR, AMBIENT);
        h.set_trigger(true);
        h.set_ice(share);
        let h = net.add(h);
        run(&mut net, 10.0);
        let h = net.get(h).unwrap();
        (h.total() as f64 / 10.0, h.struck().1.value(), 1e3 * h.flow().value() / REFERENCE_DENSITY.value())
    };
    let (rate, energy, litres) = iced(0.0);
    let (slow, soft, less) = iced(0.5);
    println!("clear {rate:.1} Hz {energy:.1} J {litres:.1} L/s; half iced {slow:.1} Hz {soft:.1} J {less:.1} L/s");
    close(soft / energy, 0.5, 0.02);
    close(slow / rate, 1.0 / core::f64::consts::SQRT_2, 0.03);
    assert!(less < 0.8 * litres, "it still takes {less:.1} L/s of its {litres:.1}");
    let (stopped, _, dry) = iced(1.0);
    assert!(stopped == 0.0 && dry < 1e-9, "it still runs iced over: {stopped} Hz on {dry:.3} L/s");
    // Four fifths iced it still runs, on the fifth of its pressure that is left: a fifth of the work at half the
    // rate. Only when the ice leaves it under the pressure its valve comes in at does it stop.
    let (crawl, feeble, _) = iced(0.8);
    close(feeble / energy, 0.2, 0.02);
    close(crawl / rate, 0.447, 0.03);
    let (last, _, drip) = iced(0.95);
    assert!(last == 0.0 && drip < 1e-9, "it still runs under its valve's own pressure: {last} Hz on {drip:.3} L/s");
}
