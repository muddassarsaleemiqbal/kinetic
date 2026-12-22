//! The induction motor on the network: AC-04 to AC-07 and EM-02 (`validation.md` §2.2, `machines-electric.md` §8.1).

use kn_math::Complex;
use kn_units::{Henries, Ohms, Radians, RadiansPerSecond, Seconds, Volts};

use crate::{InductionMotor, MotorCircuit, Source};
use kn_net_core::{Domain, Handle, Network, Node, PortMotion};

pub(crate) const DT: Seconds = Seconds::new(1.0 / 240.0);
/// 50 Hz.
pub(crate) const OMEGA: f64 = 100.0 * core::f64::consts::PI;
/// 400 V line to line, per phase.
pub(crate) const PHASE: f64 = 230.940_107_675_850_3;

/// `true` if `got` is within `tolerance` (a fraction) of `want`.
pub(crate) fn close(got: f64, want: f64, tolerance: f64) -> bool {
    (got - want).abs() <= tolerance * want.abs()
}

/// AC-04's motor: four poles, 400 V, 50 Hz, its star-equivalent circuit per phase.
pub(crate) const AC04: MotorCircuit = MotorCircuit {
    r1: Ohms::new(0.35),
    x1: Ohms::new(0.85),
    r2: Ohms::new(0.30),
    x2: Ohms::new(0.85),
    outer: None,
    xm: Ohms::new(28.0),
    rc: None,
    poles: 4,
    rated: RadiansPerSecond::new(OMEGA),
};

/// A stiff supply: phase EMF `emf` at `omega` behind 1 µΩ, its star point earthed.
pub(crate) struct Bus {
    pub net: Network<Complex>,
    pub source: Handle<Source>,
    pub lines: [Node; 3],
}

pub(crate) fn bus(emf: f64, omega: f64) -> Bus {
    let mut net = Network::<Complex>::default();
    let lines = [0; 3].map(|_| net.node(Domain::Electric));
    let [a, b, c] = lines;
    let source = net.add(Source::balanced(
        [a, b, c, Node::REFERENCE],
        Volts::new(emf),
        0.0,
        Ohms::new(1e-6),
        Henries::new(1e-9),
    ));
    net.set_frequency(RadiansPerSecond::new(omega));
    Bus { net, source, lines }
}

/// The shaft's rate at slip `s` on a 50 Hz four-pole field.
pub(crate) fn rate(s: f64) -> RadiansPerSecond {
    RadiansPerSecond::new((1.0 - s) * OMEGA / 2.0)
}

pub(crate) fn turn(net: &mut Network<Complex>, m: Handle<InductionMotor>, rate: RadiansPerSecond) {
    net.set_motion(m, PortMotion::Turning { angle: Radians::ZERO, rate });
}

/// AC-04 (Fitzgerald et al. §6.4; Chapman §7.4): the motor DOL on a stiff 400 V bus. Locked rotor 128.8 A and
/// 89.51 N·m; breakdown at `s = R₂' / |Z_th + j X₂'|` = 0.1753 with 235.1 N·m; full load at `s` = 0.028 (1,458 rpm)
/// 22.05 A, 82.37 N·m, 12.58 kW and power factor 0.880. Tolerance 0.5 %.
#[test]
fn ac04_dol_locked_rotor_breakdown_and_full_load() {
    let mut b = bus(PHASE, OMEGA);
    let n = b.net.node(Domain::Electric);
    let [x, y, z] = b.lines;
    let m = b.net.add(InductionMotor::star([x, y, z, n], AC04));
    for (s, amps, torque) in [(1.0, 128.79, 89.507), (0.175_335, 0.0, 235.05), (0.028, 22.052, 82.367)] {
        turn(&mut b.net, m, rate(s));
        b.net.step(DT).unwrap();
        let motor = b.net.get(m).unwrap();
        let tau = motor.torque().value();
        assert!(close(tau, torque, 0.005), "s {s}: {tau} N·m, expected {torque}");
        if amps > 0.0 {
            let i = motor.currents()[0].value();
            assert!(close(i, amps, 0.005), "s {s}: {i} A, expected {amps}");
        }
        if s == 0.028 {
            let p = tau * rate(s).value();
            assert!(close(p, 12_576.0, 0.005), "{p} W");
            let input = motor.input();
            let pf = input.re / input.abs();
            assert!(close(pf, 0.880, 0.005), "power factor {pf}");
            let delivered = b.net.get(b.source).unwrap().power();
            assert!(
                (delivered - input).abs() < 1e-6 * input.abs(),
                "the bus gave {delivered:?}, the motor drew {input:?}"
            );
        }
    }
    // Breakdown is the curve's peak: a little either side gives less.
    let peak = |s: f64, b: &mut Bus| {
        turn(&mut b.net, m, rate(s));
        b.net.step(DT).unwrap();
        b.net.get(m).unwrap().torque().value()
    };
    let top = peak(0.175_335, &mut b);
    assert!(peak(0.165, &mut b) < top && peak(0.186, &mut b) < top);
}

/// EM-02 (Chapman §7.8): one phase open (a blown fuse). At standstill the forward and backward fields are equal, the
/// motor hums with no torque, and its two live lines carry `V_LL / (2 |Z(1)|)` = `√3/2` of the DOL current.
/// Tolerance: under 10⁻³ N·m; the current 0.5 %.
#[test]
fn em02_single_phasing_has_no_locked_rotor_torque() {
    let mut b = bus(PHASE, OMEGA);
    let n = b.net.node(Domain::Electric);
    let open = b.net.node(Domain::Electric);
    let [x, y, _] = b.lines;
    let m = b.net.add(InductionMotor::star([x, y, open, n], AC04));
    turn(&mut b.net, m, rate(1.0));
    b.net.step(DT).unwrap();
    let motor = b.net.get(m).unwrap();
    assert!(motor.torque().value().abs() < 1e-3, "{} N·m", motor.torque().value());
    let want = 128.79 * libm::sqrt(3.0) / 2.0;
    let [ia, ib, ic] = motor.currents().map(|a| a.value());
    assert!(close(ia, want, 0.005) && close(ib, want, 0.005), "{ia} A, {ib} A, expected {want}");
    assert!(ic < 1e-3, "the open phase carries {ic} A");
}
