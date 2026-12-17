//! The synchronous machine on a hand-solved bus: AC-08's steady state and EM-03's fault survival.
//!
//! The bus is one balanced node: each machine an EMF `E` behind `Z = R_a + j ω_ref L″`, a load admittance `Y` per
//! phase, so `V = Σ (E/Z) / (Σ 1/Z + Y)` in phase A, and each machine's current is `(E − V) / Z`. A bolted fault holds
//! `V = 0`. This is the network `kn-net-ac` solves for the same circuit, written out so this crate's tests stand alone.

use kn_math::Complex;
use kn_units::{Radians, RadiansPerSecond, Seconds, VoltAmperes, Volts};

use super::{Avr, AvrSettings, Supply, SyncMachine, SyncParams, machine::phase};

pub(super) const DT: Seconds = Seconds::new(1.0 / 240.0);
pub(super) const OMEGA: f64 = 2.0 * core::f64::consts::PI * 50.0;

/// What the bus holds the machines' terminals to.
#[derive(Clone, Copy, Debug)]
pub(super) enum Load {
    /// A load admittance per phase (siemens).
    Admittance(Complex),
    /// A bolted three-phase fault at the terminals.
    Fault,
}

/// A set: its machine, its regulator, and its shaft.
pub(super) struct Set {
    pub machine: SyncMachine,
    pub avr: Avr,
    pub angle: f64,
    pub rate: f64,
}

impl Set {
    pub(super) fn new(params: SyncParams, avr: AvrSettings, efd: f64, delta: f64) -> Self {
        let p = f64::from(params.poles) / 2.0;
        Self { machine: SyncMachine::new(params, efd), avr: Avr::new(avr, efd), angle: delta / p, rate: OMEGA / p }
    }

    fn z(&self, frequency: f64) -> Complex {
        let (r, l) = self.machine.impedance();
        Complex::new(r.value(), frequency * l.value())
    }
}

/// What one step of the bus gave: its phase A voltage and each set's phase A current (RMS phasors).
pub(super) struct Solved {
    pub voltage: Complex,
    pub currents: Vec<Complex>,
}

/// One step: sets every machine's motion against the reference (`theta`, `frequency`), solves the bus, and commits
/// each machine and regulator over `DT` with the currents it gave.
pub(super) fn step(sets: &mut [Set], load: Load, theta: f64, frequency: f64) -> Solved {
    for s in sets.iter_mut() {
        s.machine.set_motion(
            Radians::new(s.angle),
            RadiansPerSecond::new(s.rate),
            Radians::new(theta),
            RadiansPerSecond::new(frequency),
        );
    }
    let voltage = match load {
        Load::Fault => Complex::ZERO,
        Load::Admittance(y) => {
            let (mut num, mut den) = (Complex::ZERO, y);
            for s in sets.iter() {
                let z = s.z(frequency);
                num += s.machine.emf()[0] / z;
                den += Complex::ONE / z;
            }
            num / den
        }
    };
    let mut currents = Vec::with_capacity(sets.len());
    for s in sets.iter_mut() {
        let i = (s.machine.emf()[0] - voltage) / s.z(frequency);
        let p = *s.machine.params();
        let v = voltage.abs() / p.phase_voltage();
        let q = 3.0 * (voltage * i.conj()).im / p.rating.value();
        let nu = s.rate * f64::from(p.poles) / 2.0 / p.rated.value();
        let efd = s.avr.efd();
        s.machine.commit(&core::array::from_fn(|k| i * phase(k)), efd, DT);
        s.avr.step(v, q, nu, DT);
        currents.push(i);
    }
    Solved { voltage, currents }
}

/// Runs a set whose speed is held at rated for `seconds`, returning the last step.
fn held(set: &mut Set, load: Load, seconds: f64, mut each: impl FnMut(&Set, &Solved)) -> Solved {
    let mut last = Solved { voltage: Complex::ZERO, currents: Vec::new() };
    let mut n = 0_u32;
    while f64::from(n) * DT.value() < seconds - 0.5 * DT.value() {
        let theta = OMEGA * DT.value() * f64::from(n);
        let p = f64::from(set.machine.params().poles) / 2.0;
        let delta = set.machine.delta().value();
        last = step(core::slice::from_mut(set), load, theta, OMEGA);
        each(set, &last);
        // Speed held: the shaft advances with the reference, so δ stays put.
        set.angle = (theta + OMEGA * DT.value() + delta) / p;
        n += 1;
    }
    last
}

/// AC-08's set: 100 kVA, 400 V, 4 poles, `X_d = X_q = 1.2`, `R_a = 0.03` (validation.md); the transient parameters are
/// typical of a set of this size (estimates; they do not change the steady state).
fn ac08() -> SyncParams {
    SyncParams {
        rating: VoltAmperes::new(100e3),
        line: Volts::new(400.0),
        poles: 4,
        rated: RadiansPerSecond::new(OMEGA),
        xd: 1.2,
        xq: 1.2,
        xd1: 0.25,
        xd2: 0.15,
        ra: 0.03,
        td0: Seconds::new(2.0),
        td0_2: Seconds::new(0.03),
        tq0_2: Seconds::new(0.05),
        damping: 0.0,
    }
}

fn regulator(ceiling: f64, supply: Supply) -> AvrSettings {
    AvrSettings { set: 1.0, kp: 10.0, ki: 20.0, droop: 0.0, knee: 0.0, ceiling, exciter: Seconds::new(0.05), supply }
}

/// AC-08: at rated voltage into 1.28 + j0.96 Ω (1 pu at 0.8 PF lag) the field settles at 457.76 V and the power angle
/// at 28.375°; into 1.6 Ω (1 pu at unity), 365.22 V and 49.36° (`E_f = V + I (R_a + j X_d)` by hand). The air-gap
/// power is the load's plus the stator's copper loss.
#[test]
fn ac08_the_steady_state_is_the_phasor_diagram() {
    for (load, field, angle) in [(Complex::new(1.28, 0.96), 457.76, 28.375), (Complex::real(1.6), 365.22, 49.36)] {
        let params = ac08();
        let mut set = Set::new(params, regulator(5.0, Supply::Shunt), 1.0, 0.6);
        let y = Complex::ONE / load;
        let last = held(&mut set, Load::Admittance(y), 40.0, |_, _| {});
        let v = last.voltage;
        let efd = set.avr.efd() * params.phase_voltage();
        let power_angle = (set.machine.delta().value() - v.arg()).to_degrees();
        assert!((v.abs() / params.phase_voltage() - 1.0).abs() < 1e-4, "terminal {}", v.abs());
        assert!((efd / field - 1.0).abs() < 0.005, "field {efd:.2} V against {field}");
        assert!((power_angle - angle).abs() < 0.5, "power angle {power_angle:.3}° against {angle}");
        let i = last.currents.first().copied().unwrap_or(Complex::ZERO);
        let out = 3.0 * (v * i.conj()).re + 3.0 * i.norm_sqr() * params.ra * params.base_impedance();
        let shaft = -set.machine.torque().value() * set.rate;
        assert!((shaft / out - 1.0).abs() < 1e-9, "shaft {shaft:.1} W against {out:.1} W");
    }
}

/// EM-03's set: 250 kVA, 690 V, `x″_d = 0.12` and `R = 0.15 X″_d` (IEC 60909-0's generator values, validation.md);
/// the rest typical (estimates).
fn em03() -> SyncParams {
    SyncParams {
        rating: VoltAmperes::new(250e3),
        line: Volts::new(690.0),
        poles: 4,
        rated: RadiansPerSecond::new(OMEGA),
        xd: 2.5,
        xq: 1.5,
        xd1: 0.2,
        xd2: 0.12,
        ra: 0.15 * 0.12,
        td0: Seconds::new(3.0),
        td0_2: Seconds::new(0.03),
        tq0_2: Seconds::new(0.05),
        damping: 0.0,
    }
}

/// EM-03: a bolted fault at the terminals from no load. The first current is `E″ / |Z″|`; a PMG-fed regulator whose
/// ceiling is `3 |R_a + j X_d|` sustains 3 rated current from 5 s to 10 s, as IEC 60034-1's and the makers' 300 %
/// short-circuit rating has it; a shunt-fed one's ceiling falls with the voltage and the current collapses.
#[test]
fn em03_a_pmg_sustains_three_times_rated_and_a_shunt_collapses() {
    for supply in [Supply::Pmg, Supply::Shunt] {
        let params = em03();
        let ceiling = 3.0 * Complex::new(params.ra, params.xd).abs();
        let mut set = Set::new(params, regulator(ceiling, supply), 1.0, 0.0);
        held(&mut set, Load::Admittance(Complex::ZERO), 1.0, |_, _| {});
        let base = params.base_current();
        let mut first = None;
        let (mut low, mut high) = (f64::INFINITY, 0.0_f64);
        let mut t = 0.0;
        let last = held(&mut set, Load::Fault, 10.0, |_, solved| {
            let i = solved.currents.first().map_or(0.0, |i| i.abs()) / base;
            first.get_or_insert(i);
            t += DT.value();
            if t >= 5.0 {
                low = low.min(i);
                high = high.max(i);
            }
        });
        let expected = 1.0 / Complex::new(params.ra, params.xd2).abs();
        let first = first.unwrap_or(0.0);
        assert!((first / expected - 1.0).abs() < 0.005, "first {first:.3} pu against {expected:.3}");
        let end = last.currents.first().map_or(0.0, |i| i.abs()) / base;
        match supply {
            Supply::Pmg => {
                assert!((low / 3.0 - 1.0).abs() < 0.05 && (high / 3.0 - 1.0).abs() < 0.05, "{low} to {high}")
            }
            Supply::Shunt => assert!(end < 0.05, "a shunt regulator sustained {end:.3} pu"),
        }
    }
}

/// The synchroscope reads two sides on different frames by their absolute angles, and the relay permits only inside
/// all three limits.
#[test]
fn the_synchroscope_reads_absolute_angles() {
    use super::{Side, SyncCheck, synchroscope::read};
    let deg = core::f64::consts::PI / 180.0;
    let gen_side = Side {
        voltage: Complex::polar(1.01, 30.0 * deg),
        frame: Radians::new(10.0 * deg),
        frequency: RadiansPerSecond::new(OMEGA + 0.3),
    };
    let bus = Side {
        voltage: Complex::polar(1.0, 0.0),
        frame: Radians::new(35.0 * deg),
        frequency: RadiansPerSecond::new(OMEGA),
    };
    let r = read(gen_side, bus);
    assert!((r.angle.value() / deg - 5.0).abs() < 1e-9);
    assert!((r.slip.value() - 0.3 / (2.0 * core::f64::consts::PI)).abs() < 1e-12);
    assert!(SyncCheck::IEEE_1547.permits(&r));
    let wide = Side { frame: Radians::new(400.0 * deg), ..gen_side };
    let r = read(wide, bus);
    assert!((r.angle.value() / deg - 35.0).abs() < 1e-9, "wrapped {}", r.angle.value() / deg);
    assert!(!SyncCheck::IEEE_1547.permits(&r));
    let fast = Side { frequency: RadiansPerSecond::new(OMEGA + 1.0), ..gen_side };
    assert!(!SyncCheck::IEEE_1547.permits(&read(fast, bus)));
}

/// With its field held and no stator resistance a bolted fault leaves the flux states a linear pair,
/// `T′d0 E′q' = E_fd − E′q − (X_d − X′_d) E″q/X″` and `T″d0 E″q' = E′q − E″q X′_d/X″`, whose exact solution (by its
/// matrix exponential) the stepping must follow, the current being `E″q / X″`. The classical envelope (Kundur §5.1,
/// eq. 5.28; `T′_d = T′d0 X′_d/X_d`, `T″_d = T″d0 X″_d/X′_d`) is that pair's solution only where its two time
/// constants separate well; here its transient mode is 0.222 s against the classical 0.240 s (§198).
#[test]
fn a_held_field_decays_by_its_exact_solution() {
    let params = SyncParams { ra: 0.0, ..em03() };
    let held_field = AvrSettings { kp: 0.0, ki: 0.0, ..regulator(10.0, Supply::Pmg) };
    let mut set = Set::new(params, held_field, 1.0, 0.0);
    let (xd, x1, x2) = (params.xd, params.xd1, params.xd2);
    let (t1, t2) = (params.td0.value(), params.td0_2.value());
    let a = [[-1.0 / t1, -(xd - x1) / (x2 * t1)], [1.0 / t2, -x1 / (x2 * t2)]];
    let trace = a[0][0] + a[1][1];
    let det = a[0][0] * a[1][1] - a[0][1] * a[1][0];
    let root = kn_math::det::sqrt(trace * trace / 4.0 - det);
    let (l1, l2) = (trace / 2.0 + root, trace / 2.0 - root);
    let steady = [x1 / xd, x2 / xd];
    let d0 = [1.0 - steady[0], 1.0 - steady[1]];
    let exact = |t: f64| {
        // e^{At} = (e^{λ₁t}(A − λ₂) − e^{λ₂t}(A − λ₁)) / (λ₁ − λ₂); only the second row is needed.
        let (e1, e2) = (kn_math::det::exp(l1 * t), kn_math::det::exp(l2 * t));
        let row = [(e1 - e2) * a[1][0], e1 * (a[1][1] - l2) - e2 * (a[1][1] - l1)];
        (steady[1] + (row[0] * d0[0] + row[1] * d0[1]) / (l1 - l2)) / x2
    };
    assert!((-1.0 / l1 - 0.222).abs() < 0.001, "transient mode {}", -1.0 / l1);
    let mut t = 0.0;
    let mut worst = 0.0_f64;
    held(&mut set, Load::Fault, 3.0, |_, solved| {
        let i = solved.currents.first().map_or(0.0, |i| i.abs()) / params.base_current();
        worst = worst.max((i / exact(t) - 1.0).abs());
        t += DT.value();
    });
    assert!(worst < 0.02, "{worst}");
}
