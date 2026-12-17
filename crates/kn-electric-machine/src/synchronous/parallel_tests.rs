//! Sets on free shafts: EM-04's synchronising and AC-09's sharing.
//!
//! Each set's prime mover is a stand-in for 1.19's engine: a PI governor on its electrical frequency against its droop
//! line's reference, giving a torque per unit of the set's base torque, which holds the droop line exactly in steady
//! state as an engine's isochronous-capable governor does. Each shaft steps by the coupling protocol 1.19 will run:
//! the machine's drive (its torque and its damping, the damping taken implicitly), then the rate, then the angle.

use kn_math::Complex;
use kn_units::{Hertz, KilogramMetersSquared, Radians, RadiansPerSecond, VoltAmperes, Watts};

use super::sharing::{Droop, Rotor, reference, share_bias};
use super::synchroscope::{Side, SyncCheck, read};
use super::tests::{DT, Load, OMEGA, Set, Solved, ac08, em03, regulator, step};
use super::{Supply, SyncParams};

const TAU: f64 = 2.0 * core::f64::consts::PI;

/// A set's inertia for an inertia constant `h` seconds: `J = 2 H S / ω_m²`.
fn inertia(params: &SyncParams, h: f64) -> f64 {
    let w = params.rated_speed().value();
    2.0 * h * params.rating.value() / (w * w)
}

/// A prime mover's governor.
struct Governor {
    droop: Droop,
    /// The load-share line's mean per-unit load, when connected, and the bias's gain.
    share: Option<(f64, Hertz)>,
    kp: f64,
    ki: f64,
    integral: f64,
    power: f64,
}

impl Governor {
    fn new(droop: Droop) -> Self {
        Self { droop, share: None, kp: 20.0, ki: 20.0, integral: 0.0, power: 0.0 }
    }

    /// Its torque, per unit of its set's base torque, for the set's electrical frequency `f`.
    fn step(&mut self, f: f64) -> f64 {
        let own = self.power / self.droop.rated.value();
        let bias = self.share.map_or(0.0, |(mean, gain)| share_bias(gain, Some(mean), own).value());
        let error = (self.droop.reference(Watts::new(self.power)).value() + bias - f) / self.droop.nominal.value();
        self.integral += self.ki * error * DT.value();
        self.kp * error + self.integral
    }
}

/// An island of sets: their machines, governors and inertias, and its reference angle.
struct Island {
    sets: Vec<Set>,
    governors: Vec<Option<Governor>>,
    inertia: Vec<f64>,
    theta: f64,
    frequency: f64,
}

impl Island {
    /// One step: the bus with the reference at the sets' centre of inertia, or the grid's where there is one.
    fn step(&mut self, load: Load) -> Solved {
        self.frequency = match load {
            Load::Grid(..) => OMEGA,
            _ => {
                let rotors: Vec<Rotor> = self
                    .sets
                    .iter()
                    .zip(&self.inertia)
                    .map(|(s, &j)| Rotor {
                        inertia: KilogramMetersSquared::new(j),
                        poles: s.machine.params().poles,
                        speed: RadiansPerSecond::new(s.rate),
                    })
                    .collect();
                reference(&rotors).map_or(OMEGA, |w| w.value())
            }
        };
        let solved = step(&mut self.sets, load, self.theta, self.frequency);
        let h = DT.value();
        for (k, s) in self.sets.iter_mut().enumerate() {
            let p = f64::from(s.machine.params().poles) / 2.0;
            let i = solved.currents.get(k).copied().unwrap_or(Complex::ZERO);
            let mover = match self.governors.get_mut(k).and_then(Option::as_mut) {
                Some(g) => {
                    g.power = 3.0 * (solved.voltage * i.conj()).re;
                    g.step(p * s.rate / TAU) * s.machine.params().base_torque()
                }
                None => 0.0,
            };
            let drive = s.machine.drive();
            let j = self.inertia.get(k).copied().unwrap_or(1.0);
            s.rate = (j * s.rate + h * (mover + drive.torque.value())) / (j + h * drive.damping.value());
            s.angle += h * s.rate;
        }
        self.theta += h * self.frequency;
        solved
    }
}

/// AC-09's sets: 125 kVA and 250 kVA (100 kW and 200 kW at 0.8 PF), 400 V, AC-08's per-unit machine with an
/// amortisseur, inertia constants of 1 s (an estimate typical of diesel sets).
fn ac09(rating: f64, active: f64, no_load: f64, droop: f64, k_q: f64) -> (Set, Governor, f64) {
    let params = SyncParams { rating: VoltAmperes::new(rating), damping: 2.0, ..ac08() };
    let avr = super::AvrSettings { droop: k_q, ..regulator(5.0, Supply::Shunt) };
    let set = Set::new(params, avr, 1.0, 0.3);
    let line = Droop { no_load: Hertz::new(no_load), droop, nominal: Hertz::new(50.0), rated: Watts::new(active) };
    (set, Governor::new(line), inertia(&params, 1.0))
}

fn island(sets: Vec<(Set, Governor, f64)>) -> Island {
    let mut island =
        Island { sets: Vec::new(), governors: Vec::new(), inertia: Vec::new(), theta: 0.0, frequency: OMEGA };
    for (s, g, j) in sets {
        island.sets.push(s);
        island.governors.push(Some(g));
        island.inertia.push(j);
    }
    island
}

/// Runs an island for `seconds` and returns its last step.
fn run(island: &mut Island, load: Load, seconds: f64) -> Solved {
    let mut last = Solved { voltage: Complex::ZERO, currents: Vec::new() };
    let mut t = 0.0;
    while t < seconds {
        last = island.step(load);
        t += DT.value();
    }
    last
}

fn powers(solved: &Solved) -> Vec<(f64, f64)> {
    solved
        .currents
        .iter()
        .map(|&i| {
            let s = solved.voltage * i.conj();
            (3.0 * s.re, 3.0 * s.im)
        })
        .collect()
}

/// AC-09 (a) and (b): 210 kW of resistive load at rated voltage. (a) Both at 4 % from 52 Hz: 70 and 140 kW at
/// 50.60 Hz; (b) 3 % and 5 % from 51.5 Hz: 95.45 and 114.55 kW at 50.068 Hz (by hand, validation.md). The voltage is
/// held at rated, so the load is exactly 210 kW.
#[test]
fn ac09_droop_shares_by_its_lines() {
    let y = Complex::real(210e3 / (3.0 * (400.0 / kn_math::det::sqrt(3.0)) * (400.0 / kn_math::det::sqrt(3.0))));
    for (droops, no_load, expected, f) in
        [([0.04, 0.04], 52.0, [70e3, 140e3], 50.60), ([0.03, 0.05], 51.5, [95.45e3, 114.55e3], 50.068)]
    {
        let mut isl =
            island(vec![ac09(125e3, 100e3, no_load, droops[0], 0.0), ac09(250e3, 200e3, no_load, droops[1], 0.0)]);
        let last = run(&mut isl, Load::Admittance(y), 60.0);
        let p = powers(&last);
        let frequency = isl.frequency / TAU;
        for (k, &want) in expected.iter().enumerate() {
            let got = p.get(k).map_or(0.0, |x| x.0);
            assert!((got / want - 1.0).abs() < 0.005, "set {k}: {got:.0} W against {want:.0}");
        }
        assert!((frequency - f).abs() < 0.02, "{frequency:.4} Hz against {f}");
    }
}

/// AC-09's reactive part: both regulators with 3 % reactive droop, the load 210 kW at 0.8 PF lag at rated voltage.
/// The sets share the reactive power by rating, 1 : 2, and the bus settles at `V_set (1 − k_Q Q_pu)`.
#[test]
fn ac09_reactive_droop_shares_by_rating() {
    let v = 400.0 / kn_math::det::sqrt(3.0);
    // A load drawing `S = P + jQ` at `V` has `y = S* / V²`.
    let y = Complex::new(210e3, -157.5e3).scale(1.0 / (3.0 * v * v));
    let mut isl = island(vec![ac09(125e3, 100e3, 52.0, 0.04, 0.03), ac09(250e3, 200e3, 52.0, 0.04, 0.03)]);
    let last = run(&mut isl, Load::Admittance(y), 60.0);
    let p = powers(&last);
    let (q1, q2) = (p.first().map_or(0.0, |x| x.1), p.get(1).map_or(0.0, |x| x.1));
    assert!((q2 / q1 - 2.0).abs() < 0.01, "{q1:.0} and {q2:.0} var");
    let q_pu = q1 / 125e3;
    let bus = last.voltage.abs() / v;
    assert!((bus - (1.0 - 0.03 * q_pu)).abs() < 1e-3, "{bus:.5} pu at {q_pu:.4} pu reactive");
    assert!((p.first().map_or(0.0, |x| x.0) * 2.0 / p.get(1).map_or(1.0, |x| x.0) - 1.0).abs() < 0.005);
}

/// Isochronous sharing over a load-share line: with no droop each set's reference is 50 Hz biased by the line, so
/// the island holds 50.00 Hz and the sets share by rating.
#[test]
fn a_load_share_line_holds_frequency_and_shares_by_rating() {
    let y = Complex::real(210e3 / (3.0 * (400.0 / kn_math::det::sqrt(3.0)) * (400.0 / kn_math::det::sqrt(3.0))));
    let mut isl = island(vec![ac09(125e3, 100e3, 50.0, 0.0, 0.0), ac09(250e3, 200e3, 50.0, 0.0, 0.0)]);
    let mut t = 0.0;
    let mut last = Solved { voltage: Complex::ZERO, currents: Vec::new() };
    while t < 60.0 {
        let own: Vec<f64> = isl.governors.iter().flatten().map(|g| g.power / g.droop.rated.value()).collect();
        let mean = own.iter().sum::<f64>() / 2.0;
        for g in isl.governors.iter_mut().flatten() {
            g.share = Some((mean, Hertz::new(2.5)));
        }
        last = isl.step(Load::Admittance(y));
        t += DT.value();
    }
    let p = powers(&last);
    assert!((isl.frequency / TAU - 50.0).abs() < 0.02, "{} Hz", isl.frequency / TAU);
    let (p1, p2) = (p.first().map_or(0.0, |x| x.0), p.get(1).map_or(0.0, |x| x.0));
    assert!((p2 / p1 - 2.0).abs() < 0.01, "{p1:.0} and {p2:.0} W");
}

/// EM-04's incoming set: EM-03's 250 kVA machine with an amortisseur, no-load, on a free shaft (H = 1 s), onto a stiff
/// 690 V grid behind 0.01 pu.
fn incoming(delta_degrees: f64, slip: Hertz) -> (Island, Complex, Complex) {
    let params = SyncParams { damping: 2.0, ..em03() };
    let mut set = Set::new(params, regulator(3.0 * Complex::new(params.ra, params.xd).abs(), Supply::Pmg), 1.0, 0.0);
    let p = f64::from(params.poles) / 2.0;
    set.angle = delta_degrees.to_radians() / p;
    set.rate = (OMEGA + TAU * slip.value()) / p;
    let grid = Complex::real(params.phase_voltage());
    let z = Complex::new(0.0, 0.01 * params.base_impedance());
    let island = Island {
        sets: vec![set],
        governors: vec![None],
        inertia: vec![inertia(&params, 1.0)],
        theta: 0.0,
        frequency: OMEGA,
    };
    (island, grid, z)
}

fn sides(island: &mut Island, grid: Complex) -> (Side, Side) {
    let frame = Radians::new(island.theta);
    for s in &mut island.sets {
        s.machine.set_motion(Radians::new(s.angle), RadiansPerSecond::new(s.rate), frame, RadiansPerSecond::new(OMEGA));
    }
    let set = island.sets.first();
    let p = set.map_or(2.0, |s| f64::from(s.machine.params().poles) / 2.0);
    let (voltage, rate) = set.map_or((Complex::ZERO, 0.0), |s| (s.machine.emf()[0], s.rate));
    let gen_side = Side { voltage, frame, frequency: RadiansPerSecond::new(p * rate) };
    (gen_side, Side { voltage: grid, frame, frequency: RadiansPerSecond::new(OMEGA) })
}

/// EM-04: the sync-check relay blocks a close at 120° and passes one at 5° with 0.05 Hz slip. Closed at 5°, the set
/// pulls into step gently. Forced closed at 120°, the first torque is the transfer between the two EMFs through the
/// impedance between them, `Re(E (E − V)* / Z*)` per phase over the shaft's speed (by hand); the worst torque is within
/// 10 % of it and over 4 times the set's rated torque, and the current over a generator breaker's 10 `I_n`
/// instantaneous setting.
#[test]
fn em04_out_of_phase_closing() {
    let slip = Hertz::new(0.05);
    let check = SyncCheck { voltage: 0.05, slip: Hertz::new(0.2), angle: Radians::new(15f64.to_radians()) };
    for (angle, permitted) in [(120.0, false), (5.0, true)] {
        let (mut isl, grid, _) = incoming(angle, slip);
        let (g, b) = sides(&mut isl, grid);
        let r = read(g, b);
        assert!((r.angle.value().to_degrees() - angle).abs() < 1e-6);
        assert_eq!(check.permits(&r), permitted, "at {angle}°");
    }

    let (mut isl, grid, z) = incoming(5.0, slip);
    let mut worst: f64 = 0.0;
    let mut swing: f64 = 0.0;
    let params = em03();
    let base = params.base_torque();
    let mut t = 0.0;
    while t < 3.0 {
        isl.step(Load::Grid(grid, z));
        let s = isl.sets.first();
        worst = worst.max(s.map_or(0.0, |s| s.machine.torque().value().abs()) / base);
        swing = swing.max(s.map_or(0.0, |s| s.machine.delta().value().to_degrees().abs()));
        t += DT.value();
    }
    assert!(worst < 1.5 && swing < 30.0, "in-sync close: {worst:.2} pu torque, {swing:.1}° swing");

    let (mut isl, grid, z) = incoming(120.0, slip);
    let nu = (OMEGA + TAU * slip.value()) / OMEGA;
    let e = Complex::polar(nu * params.phase_voltage(), 120f64.to_radians());
    let (r, l) = isl.sets.first().map_or((0.0, 0.0), |s| {
        let (r, l) = s.machine.impedance();
        (r.value(), l.value())
    });
    let zz = Complex::new(r, OMEGA * l) + z;
    let rate = isl.sets.first().map_or(1.0, |s| s.rate);
    let analytic = 3.0 * (e * ((e - grid) / zz).conj()).re / rate / base;
    let (mut first, mut peak, mut current) = (None, 0.0_f64, 0.0_f64);
    let mut t = 0.0;
    while t < 2.0 {
        let solved = isl.step(Load::Grid(grid, z));
        let tau = isl.sets.first().map_or(0.0, |s| -s.machine.torque().value()) / base;
        first.get_or_insert(tau);
        peak = peak.max(tau.abs());
        current = current.max(solved.currents.first().map_or(0.0, |i| i.abs()) / params.base_current());
        t += DT.value();
    }
    let first = first.unwrap_or(0.0);
    assert!((first / analytic - 1.0).abs() < 1e-6, "first {first:.3} pu against {analytic:.3}");
    assert!((peak / analytic - 1.0).abs() < 0.10, "peak {peak:.3} pu against {analytic:.3}");
    assert!(peak > 4.0 * 0.8, "peak {peak:.2} pu");
    assert!(current > 10.0, "current {current:.2} pu");
}

/// M3's machines' side (plan 1.16, part 9; `docs/decisions.md` §201): twenty sets in parallel, each step its machine's
/// motion, EMF, commit and drive, its regulator, its governor and its shaft, on this file's hand-solved bus (whose own
/// arithmetic is a few complex divisions a set). Printed, not gated: the budget (`machines.md` §8) is 0.4 ms a frame
/// of four steps for all twenty, 5 µs a set-step of wall time with the network's side; `kn-net-ac`'s cost test
/// measures that side.
#[test]
fn m3_twenty_sets_a_step() {
    let y = Complex::real(2e6 / (3.0 * (400.0 / kn_math::det::sqrt(3.0)) * (400.0 / kn_math::det::sqrt(3.0))));
    let sets = (0..20).map(|k| ac09(if k % 2 == 0 { 125e3 } else { 250e3 }, 100e3, 52.0, 0.04, 0.03)).collect();
    let mut isl = island(sets);
    run(&mut isl, Load::Admittance(y), 5.0);
    let n = 2400_u32;
    let start = std::time::Instant::now();
    for _ in 0..n {
        std::hint::black_box(isl.step(Load::Admittance(y)));
    }
    let per_set = start.elapsed().as_secs_f64() / f64::from(n) / 20.0 * 1e9;
    println!("M3 machines: 20 sets, {per_set:.0} ns a set-step, one thread (budget 5,000 with the network)");
    assert!(isl.frequency.is_finite());
}
