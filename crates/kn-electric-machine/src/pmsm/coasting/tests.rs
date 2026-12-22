//! The machine behind its inverter's diodes, and shorted, against its own equations and closed forms.

use kn_units::{Amps, Henries, Ohms, VoltSecondsPerRadian};

use super::super::{PmsmParams, Point};
use super::{Behind, SIX_STEP};

fn machine(lq: f64, rs: f64) -> PmsmParams {
    PmsmParams {
        pole_pairs: 4,
        ld: Henries::new(0.25e-3),
        lq: Henries::new(lq),
        flux: VoltSecondsPerRadian::new(0.08),
        remanence: -0.0011,
        rs: Ohms::new(rs),
        current: Amps::new(400.0),
    }
}

/// EM-05's machine at 9,000 rpm on a 355 V link: the shaft gives what the link, the diodes and the copper take.
#[test]
fn what_leaves_the_shaft_is_in_the_link_and_the_losses() {
    let p = machine(0.6e-3, 0.01);
    let b = Behind::new(&p, 3_770.0, 0.08, 1.0, (0.8, 2e-3));
    let i = b.current(355.0, false);
    let link = super::BRIDGE * i * 355.0;
    assert!(i > 100.0 && (b.shaft(355.0, i) / (link + b.lost(i)) - 1.0).abs() < 1e-9, "{i} A, {link} W");
    let at = b.point(355.0, i);
    assert!((at.magnitude() / i - 1.0).abs() < 1e-12 && at.id < 0.0 && at.iq < 0.0, "{at:?}");
}

/// The circuit the table was made from, run here step by step at `u = V / E` without resistance: the machine's flux linkages
/// against terminals each on the rail its current runs to (over half an ampere either way). Its mean direct current.
fn circuit(p: &PmsmParams, u: f64) -> (f64, Point) {
    let (ld, lq, psi, vdc) = (p.ld.value(), p.lq.value(), 0.08, 400.0);
    let we = SIX_STEP * vdc / u / psi;
    let cycle = core::f64::consts::TAU / we;
    let steps = 12_000_u32;
    let h = cycle / f64::from(steps);
    let (mut fd, mut fq) = (psi, 0.0);
    let (mut sum, mut mean) = (0.0, Point::default());
    let cycles = 30;
    for k in 0..cycles * steps {
        let (id, iq) = ((fd - psi) / ld, fq / lq);
        let at = [0.0, 1.0, 2.0].map(|n| f64::from(k % steps) * h * we - n * core::f64::consts::TAU / 3.0);
        let out = at.map(|a| iq * a.sin() - id * a.cos());
        let v = out.map(|i| 0.5 * vdc * (i / 0.5).tanh());
        let middle = v.iter().sum::<f64>() / 3.0;
        let along = |f: fn(f64) -> f64| at.iter().zip(v).map(|(a, v)| (v - middle) * f(*a)).sum::<f64>() * 2.0 / 3.0;
        let (vd, vq) = (along(f64::cos), -along(f64::sin));
        (fd, fq) = (fd + h * (vd + we * fq), fq + h * (vq - we * fd));
        if k >= (cycles - 1) * steps {
            sum += out.iter().map(|i| i.max(0.0)).sum::<f64>() / f64::from(steps);
            mean.id += id / f64::from(steps);
            mean.iq += iq / f64::from(steps);
        }
    }
    (sum, mean)
}

/// The current from the table against the circuit run here, for EM-05's machine (`ξ` = 2.4, between two rows) and one with equal
/// inductances, from well over the link to barely over it: within 4 % of it or of 100 A, and its two parts
/// within 7 % of the shorted current's 320 A (worst where it comes in pulses).
#[test]
fn the_current_is_what_the_circuit_carries() {
    for (lq, u) in [(0.6e-3, 0.5), (0.6e-3, 0.667), (0.6e-3, 0.85), (0.6e-3, 0.95), (0.25e-3, 0.667), (0.25e-3, 0.9)] {
        let p = machine(lq, 0.0);
        let (dc, at) = circuit(&p, u);
        let b = Behind::new(&p, SIX_STEP * 400.0 / u / 0.08, 0.08, 1.0, (0.0, 0.0));
        let i = b.current(400.0, false);
        let got = super::BRIDGE * i;
        let point = b.point(400.0, i);
        println!("L_q {lq}, u {u}: {got:.1} A, the circuit {dc:.1}; {point:?}, the circuit {at:?}");
        assert!((got - dc).abs() < 0.04 * dc.max(100.0), "{got} A, the circuit's {dc}");
        assert!((point.id - at.id).abs() < 0.07 * 320.0 && (point.iq - at.iq).abs() < 0.07 * 320.0, "{point:?} {at:?}");
    }
}

/// A machine of saliency 4 already generating goes on below where one at rest starts, and EM-05's, at 2.4, does not.
#[test]
fn a_very_salient_machine_goes_on_generating_below_where_it_starts() {
    let at = |lq: f64, running: bool| {
        let p = machine(lq, 0.0);
        Behind::new(&p, SIX_STEP * 400.0 / 1.045 / 0.08, 0.08, 1.0, (0.0, 0.0)).current(400.0, running)
    };
    assert!(at(1.0e-3, false) <= 0.0 && at(1.0e-3, true) > 100.0, "{} A", at(1.0e-3, true));
    assert!(at(0.6e-3, true) < 10.0, "{} A", at(0.6e-3, true));
}

/// Shorted, EM-05's machine carries `ψ / L_d` = 320 A at speed and brakes little; its braking peaks at a walk, and its
/// torque times its speed is what its copper burns.
#[test]
fn a_shorted_machine_brakes_hardest_at_a_walk() {
    let p = machine(0.6e-3, 0.01);
    let at = |rpm: f64| {
        let we = rpm / 9.549_296_585_513_72 * 4.0;
        let i: Point = Behind::new(&p, we, 0.08, 1.0, (0.0, 0.0)).shorted();
        let t = p.torque(i, 0.08);
        let copper = p.copper(i);
        assert!((-t * we / 4.0 / copper - 1.0).abs() < 1e-9, "{rpm} rpm: {t} N·m, {copper} W");
        (i, t)
    };
    let (fast, little) = at(8_000.0);
    assert!((fast.magnitude() / 320.0 - 1.0).abs() < 1e-3, "{fast:?}");
    let (mut worst, mut there) = (0.0, 0.0);
    for k in 1..2_000 {
        let rpm = f64::from(k);
        let (_, t) = at(rpm);
        if t < worst {
            (worst, there) = (t, rpm);
        }
    }
    println!("shorted: {worst:.1} N·m at {there:.0} rpm, {little:.2} N·m at 8,000");
    assert!(there < 200.0 && worst < 20.0 * little);
}
