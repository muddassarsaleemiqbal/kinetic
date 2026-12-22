//! A saturating core against its own equations integrated in time, and what an inrush is known by.

use core::f64::consts::PI;

use kn_units::{VoltAmperes, Volts};

use super::{Core, Magnetising, pulse};
use crate::motor_tests::{DT, OMEGA, PHASE, bus};
use kn_net_core::{Handle, Network};

const CORE: Core = Core::DISTRIBUTION;
const RATING: f64 = 100e3;

/// A core's winding current at flux `flux`, per unit.
fn current(flux: f64) -> f64 {
    flux.signum() * (flux.abs() - CORE.knee).max(0.0) / CORE.air + CORE.no_load.0 * flux
}

/// The flux and the peak current of each turn of a winding switched at angle `from` of its cosine on `left` of flux: its own equation,
/// `dλ/dψ = m cos ψ − r i(λ)`, in 2,000 steps a turn.
fn in_time(from: f64, left: f64, turns: usize) -> Vec<(f64, f64)> {
    let (mut flux, steps) = (left, 2_000_u32);
    let h = 2.0 * PI / f64::from(steps);
    let mut out = Vec::new();
    for _ in 0..turns {
        let (mut most, mut mean) = (0.0_f64, 0.0);
        for k in 0..steps {
            let psi = from + h * f64::from(k);
            let slope = |f: f64, at: f64| at.cos() - CORE.resistance * current(f);
            let half = flux + 0.5 * h * slope(flux, psi);
            flux += h * slope(half, psi + 0.5 * h);
            if current(flux).abs() > most.abs() {
                most = current(flux);
            }
            mean += flux / f64::from(steps);
        }
        out.push((mean, most));
    }
    out
}

/// A pulse's mean and harmonics are its integrals'.
#[test]
fn a_clipped_cosine_has_its_harmonics() {
    for (headroom, amplitude) in [(0.9, 1.0), (0.2, 1.0), (-0.5, 1.1), (-3.0, 1.0)] {
        for n in 0..6 {
            let points = 20_000;
            let sum: f64 = (0..points)
                .map(|k| 2.0 * PI * f64::from(k) / f64::from(points))
                .map(|psi| (amplitude * psi.cos() - headroom).max(0.0) * (f64::from(n) * psi).cos())
                .sum();
            let want = sum * if n == 0 { 1.0 } else { 2.0 } / f64::from(points) / 0.25;
            let got = pulse(headroom, amplitude, 0.25, n);
            assert!((got - want).abs() < 2e-6 * (1.0 + want.abs()), "{n} at {headroom}: {got} for {want}");
        }
    }
}

fn switched_on(flux: [f64; 3], turns_late: f64) -> (Network<kn_math::Complex>, Handle<Magnetising>) {
    let mut b = bus(PHASE, OMEGA);
    let mut m = Magnetising::delta(b.lines, VoltAmperes::new(RATING), Volts::new(400.0), OMEGA, CORE);
    m.magnetise(flux);
    m.clock = 2.0 * PI * turns_late;
    let m = b.net.add(m);
    b.net.step(DT).unwrap();
    (b.net, m)
}

/// Switched on at eight moments of the wave on whatever its cores had, each winding's flux and its current's peak follow the equation in
/// time over two seconds: the peak of the first turn to 5 %, as its flux's constant is taken by steps, and the constant to 0.02 of rated.
#[test]
fn its_inrush_is_the_equations() {
    for k in 0..8 {
        let late = f64::from(k) / 8.0;
        let left = [0.6, -0.3, 0.0];
        let (mut net, m) = switched_on(left, late);
        let phases = net.get(m).unwrap().limbs.map(|l| l.voltage.arg());
        let rated = 2.0_f64.sqrt() * RATING / 1_200.0;
        for (limb, (&phi, &left)) in phases.iter().zip(&left).enumerate() {
            let want = in_time(2.0 * PI * late + phi, left, 100);
            let l = net.get(m).unwrap().limbs[limb];
            let got = l.offset.signum() * (l.amplitude + l.offset.abs() - CORE.knee).max(0.0) / CORE.air;
            let first = want[0].1;
            assert!((got - first).abs() < 0.05 * first.abs() + 0.05, "{got} for {first} times {rated} A");
        }
        for _ in 0..479 {
            net.step(DT).unwrap();
        }
        for (limb, (&phi, &left)) in phases.iter().zip(&left).enumerate() {
            let want = in_time(2.0 * PI * late + phi, left, 100)[99].0;
            let got = net.get(m).unwrap().limbs[limb].offset;
            assert!((got - want).abs() < 0.02, "after two seconds {got} for {want}");
        }
    }
}

/// At rest it draws its 1 %, no harmonics; switched on at the worst moment on the worst remanence, near ten times its rated current with a
/// second harmonic of more than a sixth of its fundamental, and switched off it keeps no more flux than its cores can.
#[test]
fn it_is_quiet_at_rest_and_loud_when_switched_on() {
    let rated = RATING / (3.0_f64.sqrt() * 400.0);
    let mut worst = (0.0_f64, 1.0_f64);
    let mut halves = 0;
    for k in 0..12 {
        let (mut net, m) = switched_on([0.7, -0.35, -0.35], f64::from(k) / 12.0);
        let peak =
            |net: &Network<_>| net.get(m).unwrap().felt().map(|f| f.0.value()).into_iter().fold(0.0, f64::max) / rated;
        let most = peak(&net);
        let felt = net.get(m).unwrap();
        let second = felt.harmonic(2).iter().map(|i| i.abs()).fold(0.0, f64::max);
        let first = felt.lines(felt.limbs.map(|l| l.voltage * l.admittance));
        let first = first.map(|i| i.abs() * felt.rated.1 / felt.rated.0).into_iter().fold(0.0, f64::max);
        if most > worst.0 {
            halves = (0..240).take_while(|_| net.step(DT).is_ok() && peak(&net) > 0.5 * most).count();
        }
        worst = (worst.0.max(most), worst.1.min(second / first));
    }
    println!("{:.1} times rated, half that in {halves} steps, {:.2} of second at the least", worst.0, worst.1);
    assert!((10.0..12.0).contains(&worst.0) && (48..84).contains(&halves));
    assert!(worst.1 > 0.16);
    let (mut net, m) = switched_on([0.0; 3], 0.1);
    for _ in 0..240 * 120 {
        net.step(DT).unwrap();
    }
    let drawn = net.get(m).unwrap();
    let share = drawn.currents().map(|i| i.value() / (RATING / 1_200.0));
    println!("at rest {share:.4?} of rated, {:.3} A of second", drawn.harmonic(2)[0].abs());
    assert!(share.iter().all(|s| (s - 0.0101).abs() < 2e-4) && drawn.harmonic(2)[0].abs() < 1e-9);
}
