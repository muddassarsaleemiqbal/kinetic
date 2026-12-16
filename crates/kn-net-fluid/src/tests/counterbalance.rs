//! The counterbalance valve against its hand laws: it holds, opens on its pilot, and passes oil in freely.

use kn_units::{CubicMetersPerSecond, Pascals, RadiansPerSecond, Seconds, SquareMeters};

use super::close;
use crate::{Counterbalance, HYDRAULIC_OIL};
use kn_net_core::{Ctx, Element, Node};

const CTX: Ctx = Ctx { dt: Seconds::new(1.0), omega: RadiansPerSecond::ZERO };

/// Set to 150 bar with a 3:1 pilot ratio, a 1 cm² poppet, its check rated 60 L/min.
fn valve() -> Counterbalance {
    let n = Node::REFERENCE;
    let rated = CubicMetersPerSecond::from_liters_per_minute(60.0);
    Counterbalance::new([n, n, n], Pascals::from_bar(150.0), 3.0, SquareMeters::new(1e-4), rated, HYDRAULIC_OIL)
}

/// The flow out of the load port (into V) at potentials V, L and X, Pa, of `cbv` over one step.
fn flow_out(cbv: &Counterbalance, v: [f64; 3]) -> f64 {
    let (mut flows, mut jac) = ([0.0; 3], [0.0; 9]);
    cbv.eval(&CTX, &v, &mut flows, &mut jac);
    flows[1]
}

/// The flow out of the load port at potentials V, L and X, Pa, once the poppet has settled there (a hundred 1 s
/// steps, each closing all but `1/(1 + h/τ)` = 0.36 % of what is left of its lag).
fn out_of_load(v: [f64; 3]) -> f64 {
    let mut cbv = valve();
    for _ in 0..100 {
        cbv.commit(&CTX, &v);
    }
    flow_out(&cbv, v)
}

/// A load at 100 bar with no pilot pressure is held: only the seat's leak, 5e-16 × 1e7 = 5e-9 m³/s (0.3 mL/min),
/// passes. Tolerance: under 1e-8 m³/s.
#[test]
fn a_counterbalance_valve_holds_its_load_without_pilot() {
    let q = out_of_load([0.0, 100e5, 0.0]);
    assert!(q > 0.0 && q < 1e-8, "leak {q} m³/s");
}

/// With 50 bar on its pilot the 100 bar load passes its 150 bar setting by `100 + 3 × 50 − 150` = 100 bar, so the
/// poppet is `100 / (100 + 20)` = 0.8333 open and meters `Cd a √(2 Δp / ρ)` out at 100 bar. Tolerance 0.5 % (the
/// orifice's laminar smoothing and the knee).
#[test]
fn a_counterbalance_valve_opens_on_its_pilot() {
    let rho = HYDRAULIC_OIL.density.value();
    let want = 0.61 * 1e-4 * (100.0 / 120.0) * libm::sqrt(2.0 * 100e5 / rho);
    let got = out_of_load([0.0, 100e5, 50e5]);
    assert!(close(got, want, 5e-3), "metered {got} against {want} m³/s");
    // Below the pilot's threshold (100 + 3 × 15 = 145 bar < 150) it still holds.
    assert!(out_of_load([0.0, 100e5, 15e5]) < 1e-8);
}

/// The poppet lags its pressures (`counterbalance.rs`, `LAG` = 0.06 s): from shut, a step of `h` reaches
/// `k / (1 + k)` of the opening the pressures call for, `k = h/τ`, and each further step closes that share of what is
/// left. At 100 bar on the load and 50 on the pilot the settled flow is that of `opens_on_its_pilot`; a 1/240 s step
/// from shut meters `k/(1+k)` = 0.0649 of it, the next `1 − (1/(1+k))²` = 0.1256. Tolerance 1e-9 relative (the seat's
/// leak, 5e-9 m³/s, is subtracted).
#[test]
fn a_counterbalance_valves_poppet_lags_its_pilot() {
    let ctx = Ctx { dt: Seconds::new(1.0 / 240.0), omega: RadiansPerSecond::ZERO };
    let v = [0.0, 100e5, 50e5];
    let leak = 5e-16 * 100e5;
    let settled = out_of_load(v) - leak;
    let k = (1.0 / 240.0) / 0.06;
    let mut cbv = valve();
    let step = |cbv: &Counterbalance| {
        let (mut flows, mut jac) = ([0.0; 3], [0.0; 9]);
        cbv.eval(&ctx, &v, &mut flows, &mut jac);
        flows[1] - leak
    };
    let first = step(&cbv);
    assert!(close(first, settled * k / (1.0 + k), 1e-9), "first step {first} of {settled} m³/s");
    cbv.commit(&ctx, &v);
    let second = step(&cbv);
    let want = settled * (1.0 - 1.0 / ((1.0 + k) * (1.0 + k)));
    assert!(close(second, want, 1e-9), "second step {second} against {want} m³/s");
    // Its pilot dropped after the second step, it closes over the same lag: one step keeps `1/(1+k)` of the opening.
    cbv.commit(&ctx, &v);
    let shut = [0.0, 100e5, 0.0];
    let (mut flows, mut jac) = ([0.0; 3], [0.0; 9]);
    cbv.eval(&ctx, &shut, &mut flows, &mut jac);
    let want = second / (1.0 + k);
    assert!(close(flows[1] - leak, want, 1e-9), "closing {} against {want}", flows[1] - leak);
}

/// Oil into the actuator passes the check: 1.5 bar from V to L passes its rated 60 L/min = 1e-3 m³/s, less the
/// knee's 0.1 bar: 0.9e-3 m³/s (the seated poppet's leak adds 7.5e-11). Tolerance 1e-6.
#[test]
fn a_counterbalance_valve_lets_oil_in_through_its_check() {
    let q = -out_of_load([1.5e5, 0.0, 0.0]);
    assert!(close(q, 0.9e-3, 1e-6), "check flow {q} m³/s");
}

/// Its Jacobian is the derivative of its flows (central differences, 1e-6 relative), opening and held.
#[test]
fn a_counterbalance_valves_jacobian_matches_its_flows() {
    let cbv = valve();
    for v in [[2e5, 100e5, 40e5], [10e5, 3e5, 0.0], [0.0, 120e5, 12e5]] {
        let (mut flows, mut jac) = ([0.0; 3], [0.0; 9]);
        cbv.eval(&CTX, &v, &mut flows, &mut jac);
        for col in 0..3 {
            let h = 10.0;
            let (mut up, mut down) = (v, v);
            up[col] += h;
            down[col] -= h;
            let (mut fu, mut fd, mut j) = ([0.0; 3], [0.0; 3], [0.0; 9]);
            cbv.eval(&CTX, &up, &mut fu, &mut j);
            cbv.eval(&CTX, &down, &mut fd, &mut j);
            for row in 0..3 {
                let numeric = (fu[row] - fd[row]) / (2.0 * h);
                let scale = jac.iter().fold(1e-12_f64, |m, x| m.max(x.abs()));
                assert!((jac[row * 3 + col] - numeric).abs() <= 1e-6 * scale, "∂{row}/∂{col} at {v:?}");
            }
        }
    }
}

/// A pressure held at a node through a conductance: a stiff line to the rest of a circuit.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Held {
    node: [Node; 1],
    pressure: f64,
    conductance: f64,
}

impl Element<f64> for Held {
    fn terminals(&self) -> &[Node] {
        &self.node
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        flows[0] = self.conductance * (v[0] - self.pressure);
        jac[0] = self.conductance;
    }
}

/// Issue #49: a 20 cc/rev winch motor's port (30 cc of oil) behind its counterbalance valve (210 bar, 3:1), the valve
/// port held near 30 bar and the pilot near 60 bar: the poppet sits at its knee, the check just shut, and the motor
/// turns slowly both ways. Every step must converge. In stress scene A this corner left Newton's method in a
/// two-point cycle (the poppet metering oil in let the node's balance fold) or jumping across the shut band; here
/// 6 of these 3,840 steps did not converge before.
#[test]
fn a_counterbalance_valve_at_its_knees_converges_every_step() {
    use kn_net_core::{Domain, Network, PortMotion};
    use kn_units::{CubicMeters, CubicMetersPerRadian, Radians};
    let mut unconverged = 0;
    for pv in [30.0, 31.0, 31.84, 32.5] {
        for px in [59.0, 59.72, 60.3, 61.0] {
            let oil = HYDRAULIC_OIL;
            let mut net = Network::<f64>::default();
            let mut node = || net.node(Domain::Hydraulic);
            let (v, l, x, a) = (node(), node(), node(), node());
            let held = |node, bar: f64| Held { node: [node], pressure: bar * 1e5, conductance: 2e-9 };
            net.add(held(v, pv));
            let pilot = net.add(held(x, px));
            net.add(held(a, 114.57));
            let rated = CubicMetersPerSecond::from_liters_per_minute(40.0);
            let area = SquareMeters::new(2.5e-5);
            net.add(Counterbalance::new([v, l, x], Pascals::from_bar(210.0), 3.0, area, rated, oil));
            let d = CubicMetersPerRadian::from_cc_per_rev(20.0);
            let motor = net.add(crate::HydraulicMotor::new(a, l, d, 0.92, 0.02, Pascals::from_bar(250.0), 20.0));
            net.add(crate::Volume::new(l, CubicMeters::new(3e-5), oil));
            for k in 0..240_u32 {
                let t = f64::from(k);
                let rate = RadiansPerSecond::new(0.5 * libm::sin(t * 0.05));
                net.set_motion(motor, PortMotion::Turning { angle: Radians::ZERO, rate });
                net.get_mut(pilot).unwrap().pressure = (px + 0.5 * libm::sin(t * 0.13)) * 1e5;
                unconverged += u32::from(!net.solve(Seconds::new(1.0 / 240.0)).unwrap().converged);
                net.commit();
            }
        }
    }
    assert_eq!(unconverged, 0, "unconverged steps");
}

/// The valve that works a luffing cylinder's counterbalance valves.
#[derive(Clone, Copy)]
enum Spool {
    /// A mobile bank's section with a motor spool: its lines open to the tank in neutral.
    Motor,
    /// A 4/3 tandem-centre valve: its lines shut in neutral.
    Tandem,
}

/// An unconverged step: its start's cap end and line pressures (bar), its tick, iterations and residual.
type Unconverged = (f64, f64, f64, u32, f64);

/// How a run of [`luffing`] went: its unconverged steps, each start's higher line at the end (Pa), and the short steps
/// its folded steps were taken in (`kn_net_core`'s `network::substep`).
struct Luffed {
    unconverged: Vec<Unconverged>,
    vented: Vec<f64>,
    substeps: u32,
}

/// A luffing cylinder (200 mm bore, 140 mm rod, 1 m stroke) resting on its bottom stop behind two cross-piloted
/// counterbalance valves (210 bar, 4.5:1) at the ends of 8 m hoses from a centred valve worked as `spool`; the cap end
/// holds the boom at about 176 bar, the rod end about 35, and the lines start at 39 and 7 bar. The boom's bounce on
/// the stop works the rod at up to 0.18 m/s. Nine starts of 480 steps at `dt`.
fn luffing_on_its_stop(spool: Spool, dt: f64) -> Luffed {
    luffing(spool, dt, &[(176.0, 35.0), (170.0, 38.0), (180.0, 30.0)], |tick| 0.18 * libm::sin(tick * 0.7) - 0.05)
}

/// The luffing cylinder of [`luffing_on_its_stop`] from each of `starts` (cap and rod end, bar) and each of three line
/// pressures, its rod driven at `rate(tick)` m/s after 40 ticks at rest.
fn luffing(spool: Spool, dt: f64, starts: &[(f64, f64)], rate: impl Fn(f64) -> f64) -> Luffed {
    use kn_net_core::{Domain, Network, PortMotion};
    use kn_units::{Meters, MetersPerSecond};
    let oil = HYDRAULIC_OIL;
    let (mut unconverged, mut vented, mut substeps) = (Vec::new(), Vec::new(), 0);
    for &(pa, pb) in starts {
        for (la, lb) in [(39.0, 7.0), (40.0, 7.8), (38.0, 6.5)] {
            let mut net = Network::<f64>::default();
            let mut node = || net.node(Domain::Hydraulic);
            let (p, t, a, b, va, vb, ca, cb) = (node(), node(), node(), node(), node(), node(), node(), node());
            net.add(Held { node: [p], pressure: 20e5, conductance: 1e-8 });
            net.add(Held { node: [t], pressure: 1e5, conductance: 1e-8 });
            let area = SquareMeters::new(1.2e-4);
            match spool {
                Spool::Motor => {
                    net.add(crate::SectionalValve::new([p, t, p, t, a, b], area, area, oil));
                }
                Spool::Tandem => {
                    net.add(crate::DirectionalValve::new([p, t, a, b], area, oil));
                }
            }
            for (from, to) in [(a, va), (b, vb)] {
                let mid = net.node(Domain::Hydraulic);
                let half = core::f64::consts::FRAC_PI_4 * 0.016 * 0.016 * 4.0 / 2.0;
                for (x, y) in [(from, mid), (mid, to)] {
                    net.add(crate::Hose::new(x, y, Meters::new(0.016), Meters::new(4.0), oil));
                    net.add(crate::Volume::new(x, kn_units::CubicMeters::new(half), oil));
                    net.add(crate::Volume::new(y, kn_units::CubicMeters::new(half), oil));
                }
            }
            let rated = CubicMetersPerSecond::from_liters_per_minute(150.0);
            let (set, poppet) = (Pascals::from_bar(210.0), SquareMeters::new(1.2e-4));
            net.add(Counterbalance::new([va, ca, vb], set, 4.5, poppet, rated, oil));
            net.add(Counterbalance::new([vb, cb, va], set, 4.5, poppet, rated, oil));
            let cyl = net.add(crate::Cylinder::new(ca, cb, Meters::new(0.2), Meters::new(0.14), Meters::new(1.0), oil));
            let preloads: Vec<_> = [(ca, pa), (cb, pb), (va, la), (vb, lb), (a, la), (b, lb)]
                .into_iter()
                .map(|(n, bar)| net.add(Held { node: [n], pressure: bar * 1e5, conductance: 1e-6 }))
                .collect();
            let slide = |x: f64, v: f64| PortMotion::Sliding { travel: Meters::new(x), rate: MetersPerSecond::new(v) };
            let mut travel = 5e-4;
            // The motion's own clock is 240 Hz whatever the step: finer steps follow the same bounce.
            let per = (1.0 / 240.0 / dt).round();
            let (mut k, end) = (0.0_f64, 480.0 * per);
            while k < end {
                let tick = (k / per).floor();
                if k == 40.0 * per {
                    for &h in &preloads {
                        net.get_mut(h).unwrap().conductance = 0.0;
                    }
                }
                // The boom bounces on the stop: the rod is driven in at up to 0.18 m/s and thrown back.
                let rate = if tick < 40.0 { 0.0 } else { rate(tick) };
                net.set_motion(cyl, slide(travel, rate));
                let r = net.solve(Seconds::new(dt)).unwrap();
                // A step its short steps carried is converged only within its tolerance (the round 10a review,
                // finding 7: one read "converged" beside the failed whole step's residual).
                if !r.converged || r.residual > 1.0 {
                    unconverged.push((pa, la, tick, r.iterations, r.residual));
                }
                travel = (travel + rate * dt).clamp(0.0, 1.0);
                net.set_motion(cyl, slide(travel, rate));
                net.commit();
                let committed = net.report();
                substeps += committed.substeps;
                if !committed.converged || committed.residual > 1.0 {
                    unconverged.push((pa, la, tick, committed.iterations, net.imbalance()));
                }
                k += 1.0;
            }
            vented.push(kn_math::det::max(net.potential(va), net.potential(vb)));
        }
    }
    Luffed { unconverged, vented, substeps }
}

/// A counterbalance valve is worked from a motor spool, its lines open to the tank in neutral
/// ([`crate::SectionalValve`]), as its makers require (Sun Hydraulics, *Counterbalance Valves*): every step converges
/// and the lines vent to within 5 bar of the tank (held at 1 bar here).
#[test]
fn counterbalance_valves_on_a_motor_spool_converge_every_step() {
    let Luffed { unconverged, vented, .. } = luffing_on_its_stop(Spool::Motor, 1.0 / 240.0);
    assert!(
        unconverged.is_empty(),
        "{} unconverged steps: {:?}",
        unconverged.len(),
        &unconverged[..unconverged.len().min(8)]
    );
    assert!(vented.iter().all(|&lines| lines < 5e5), "the lines at the end: {vented:?} Pa");
}

/// Issue #63: stress scene A's luffing cylinders, on a bank's motor spools, ran Newton's method out of its 100
/// iterations three times in 12 s (round 9), each at a cylinder whose two cross-piloted counterbalance valves had one
/// poppet at its knee: Newton's method converged to a point where the Jacobian is singular, with a residual of about
/// 1e7 tolerances, and a step from it raised that 5,000-fold. The same luffing cylinder on a motor spool, its cap end
/// above the valves' setting and its rod driven in, or its rod bouncing hard, did the same in 11 of 80 such runs: the
/// step's equations fold (`docs/decisions.md`, §25). These three are among them; each must converge at every step.
/// Their steps folded while the chambers' volumes were clamped at the stroke's ends (round 22, `cylinder.rs`): a rod
/// driven onto its bottom stopped moving its chamber's oil there, and the step's equations lost their rate. With the
/// volumes linear past the ends none of the three folds; the short steps a fold takes are exercised by the tandem
/// centre's shut lines below.
#[test]
fn counterbalance_valves_on_a_motor_spool_converge_overloaded_or_bouncing() {
    let cases = [((222.0, 20.0), 0.0, -0.3), ((215.0, 20.0), 0.2, -0.01), ((205.0, 20.0), 0.05, -0.1)];
    for (start, amplitude, bias) in cases {
        let run = luffing(Spool::Motor, 1.0 / 240.0, &[start], |t| amplitude * libm::sin(t * 0.7) + bias);
        assert!(run.unconverged.is_empty(), "{start:?}: unconverged steps {:?}", run.unconverged);
    }
}

/// Issue #62: on a tandem centre the lines are shut: each one's pressure pilots the other side's valve, whose relief
/// raises the first line again, a loop gain per step of about (4.5 k g′)² ≈ 8,700 (k the line's stiffness over a
/// step, `β dt / V` = 3.9e9 Pa per m³/s; g′ a valve's flow per pascal of excess). The step's equations then fold:
/// two stable roots and an unstable one between. A player can build this; every step must converge. 154 of these 4,320
/// steps ran Newton's method out of its 100 iterations, and shorter steps alone did not cure it (still 3 at a 1/32
/// step: the snap is faster than that). The folded steps are now taken in short steps of their own, halved where they
/// fail (`docs/decisions.md`, §25). Since the poppets lag their pilots (`counterbalance.rs`, `LAG`; decisions §50) the
/// loop's gain over a step is scaled by `k/(1+k)` (0.065 at 240 Hz): at a quarter step no step folds any more, and at
/// the whole step some still do, which keeps the short steps exercised.
#[test]
fn counterbalance_valves_on_shut_lines_converge_every_step() {
    for div in [1.0, 4.0] {
        let Luffed { unconverged, substeps, .. } = luffing_on_its_stop(Spool::Tandem, 1.0 / 240.0 / div);
        assert!(
            unconverged.is_empty(),
            "a 1/{div} step: {} unconverged steps: {:?}",
            unconverged.len(),
            &unconverged[..unconverged.len().min(8)]
        );
        if div == 1.0 {
            assert!(substeps > 0, "a 1/{div} step: no step was folded");
        }
    }
}

/// A flow pushed into a node: an actuator's chamber discharging.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Push {
    node: [Node; 1],
    flow: f64,
}

impl Element<f64> for Push {
    fn terminals(&self) -> &[Node] {
        &self.node
    }

    fn eval(&self, _: &Ctx, _: &[f64], flows: &mut [f64], _: &mut [f64]) {
        flows[0] = -self.flow;
    }
}

/// A chamber's oil (0.1 to 0.15 L) behind a counterbalance valve (210 bar, 4.5:1) piloted wide open at 78 to 99 bar
/// starts 4 to 29 kPa below its line, in the poppet's shut band, then discharges 54 to 65 mL/s into the line (held
/// at zero through 1.3e-9 to 2.7e-8 m³/(s·Pa)). The poppet must meter it with a drop within its knee (about 10 kPa),
/// and every step must converge. These five are from a seeded sweep of 5,000 such
/// starts in which 7 ran Newton's method out of its 100 iterations: a step out of the shut band was limited to two
/// knee widths, and the tangent there threw it back into the band. Stress scene A (round 8) did the same on a
/// cylinder retracting at 0.58 mm/s.
#[test]
fn a_counterbalance_valve_piloted_open_from_its_shut_band_converges() {
    use kn_net_core::{Domain, Network};
    let oil = HYDRAULIC_OIL;
    let cases = [
        (-10_519.79, 7.830_66e6, 6.197_60e-5, 1.246_89e-4, 1.128_75e-8),
        (-17_487.08, 9.900_74e6, 6.150_50e-5, 1.330_53e-4, 2.687_24e-8),
        (-3_906.54, 9.867_94e6, 6.530_31e-5, 1.463_36e-4, 3.035_90e-9),
        (-28_589.20, 7.828_16e6, 5.373_48e-5, 1.034_08e-4, 1.341_54e-9),
        (-21_834.08, 8.080_04e6, 5.500_32e-5, 1.008_08e-4, 2.439_47e-9),
    ];
    let mut unconverged = Vec::new();
    for (n, &(below, pilot, discharge, volume, line_conductance)) in cases.iter().enumerate() {
        let mut net = Network::<f64>::default();
        let mut node = || net.node(Domain::Hydraulic);
        let (line, chamber, other) = (node(), node(), node());
        net.add(Held { node: [line], pressure: 0.0, conductance: line_conductance });
        net.add(Held { node: [other], pressure: pilot, conductance: 1e-6 });
        let start = net.add(Held { node: [chamber], pressure: below, conductance: 1e-5 });
        net.add(crate::Volume::new(chamber, kn_units::CubicMeters::new(volume), oil));
        let push = net.add(Push { node: [chamber], flow: 0.0 });
        let rated = CubicMetersPerSecond::from_liters_per_minute(150.0);
        let (set, poppet) = (Pascals::from_bar(210.0), SquareMeters::new(1.2e-4));
        let valve = net.add(Counterbalance::new([line, chamber, other], set, 4.5, poppet, rated, oil));
        for k in 0..30_u32 {
            if k == 20 {
                net.get_mut(start).unwrap().conductance = 0.0;
                net.get_mut(push).unwrap().flow = discharge;
            }
            let r = net.solve(Seconds::new(1.0 / 240.0)).unwrap();
            if !r.converged {
                unconverged.push((n, k, r.iterations));
            }
            net.commit();
        }
        // It meters the discharge (the round 8 review: only convergence was checked): a drop across the poppet
        // within its 0.2 bar knee (10.0 to 10.7 kPa in these five), and the discharge through it to 1 %.
        let drop = net.potential(chamber) - net.potential(line);
        let out = -net.get(valve).unwrap().flow().value();
        assert!(drop > 0.0 && drop < 2e4, "case {n}: the poppet drops {drop} Pa");
        assert!((out - discharge).abs() < 0.01 * discharge, "case {n}: it passes {out} of {discharge} m³/s");
    }
    assert!(unconverged.is_empty(), "unconverged (case, step, iterations): {unconverged:?}");
}
