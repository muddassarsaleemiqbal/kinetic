//! The single-phase motor against the textbook's worked example, a separate solution of its circuit, and what everyone knows of one:
//! without its capacitor it hums, and a push either way sets it going.

use kn_math::Complex;
use kn_units::{Farads, Henries, Ohms, Radians, RadiansPerSecond, Seconds, Volts};

use crate::{MotorCircuit, SinglePhaseMotor, Source, Starting, Switch};
use kn_net_core::{Domain, Handle, Network, Node, PortDrive, PortMotion};

const DT: f64 = 1.0 / 240.0;

struct Rig {
    net: Network<Complex>,
    motor: Handle<SinglePhaseMotor>,
    omega: f64,
}

impl Rig {
    fn new(volts: f64, omega: f64, circuit: MotorCircuit, starting: Starting) -> Self {
        let mut net = Network::<Complex>::default();
        let [l, b, c] = [0; 3].map(|_| net.node(Domain::Electric));
        let supply = [l, b, c, Node::REFERENCE];
        net.add(Source::balanced(supply, Volts::new(volts), 0.0, Ohms::new(1e-6), Henries::new(1e-9)));
        net.set_frequency(RadiansPerSecond::new(omega));
        let motor = net.add(SinglePhaseMotor::new([l, Node::REFERENCE], circuit, starting));
        Self { net, motor, omega }
    }

    /// Held at `slip` on four poles for two steps, its switch moved to suit.
    fn at(&mut self, slip: f64) -> &SinglePhaseMotor {
        let rate = RadiansPerSecond::new((1.0 - slip) * self.omega / 2.0);
        for _ in 0..2 {
            self.net.set_motion(self.motor, PortMotion::Turning { angle: Radians::ZERO, rate });
            self.net.step(Seconds::new(DT)).unwrap();
        }
        self.net.get(self.motor).unwrap()
    }

    /// Let go from `rate` with `load` N·m against its turning and 0.012 kg·m², for `seconds`; its rate at the end.
    fn run(&mut self, mut rate: f64, load: f64, seconds: f64) -> f64 {
        let j = 0.012;
        let mut t = 0.0;
        while t < seconds {
            let turning = |rate: f64| PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(rate) };
            self.net.set_motion(self.motor, turning(rate));
            self.net.solve(Seconds::new(DT)).unwrap();
            let Some(PortDrive::Torque { torque, damping }) = self.net.drive(self.motor) else { panic!() };
            let against = if rate.abs() > 0.5 {
                load.copysign(rate)
            } else {
                (torque.value() - damping.value() * rate).clamp(-load, load)
            };
            let next = (j * rate + DT * (torque.value() - against)) / (j + DT * damping.value());
            self.net.set_motion(self.motor, turning(0.5 * (rate + next)));
            self.net.commit();
            rate = next;
            t += DT;
        }
        rate
    }
}

/// The textbook's motor: a quarter horse, 110 V, 60 Hz, four poles.
fn quarter_horse() -> Rig {
    let circuit = MotorCircuit {
        r1: Ohms::new(2.02),
        x1: Ohms::new(2.79),
        r2: Ohms::new(4.12),
        x2: Ohms::new(2.12),
        outer: None,
        xm: Ohms::new(66.8),
        rc: None,
        poles: 4,
        rated: RadiansPerSecond::new(120.0 * core::f64::consts::PI),
    };
    Rig::new(110.0, 120.0 * core::f64::consts::PI, circuit, workshop().1)
}

/// A 1.5 kW, 230 V, 50 Hz compressor motor (estimates; 9 N·m at 3 % slip) and its starting winding of 200 µF.
fn workshop() -> (MotorCircuit, Starting) {
    let circuit = MotorCircuit {
        r1: Ohms::new(1.1),
        x1: Ohms::new(1.7),
        r2: Ohms::new(1.5),
        x2: Ohms::new(1.7),
        outer: None,
        xm: Ohms::new(38.0),
        rc: None,
        poles: 4,
        rated: RadiansPerSecond::new(100.0 * core::f64::consts::PI),
    };
    let starting = Starting {
        turns: 1.2,
        resistance: Ohms::new(2.5),
        reactance: Ohms::new(2.4),
        capacitor: Farads::new(200e-6),
        loss: Ohms::new(0.5),
        switch: (0.75, 0.5),
    };
    (circuit, starting)
}

fn compressor() -> Rig {
    let (circuit, starting) = workshop();
    Rig::new(230.0, 100.0 * core::f64::consts::PI, circuit, starting)
}

/// Fitzgerald, Kingsley & Umans's worked example (6th ed., §9.3, as recalled): at a slip of 0.05 it draws 3.59 A at a power factor of 0.62, and
/// its fields give 184 W, of which 147 W are left at the shaft after 37 W of core loss and friction (1 %: the book rounds
/// its impedances).
#[test]
fn a_running_motor_is_the_textbooks() {
    let mut rig = quarter_horse();
    let m = rig.at(0.05);
    assert!(!m.starting(), "its switch is open at speed");
    let (amps, s) = (m.current().value(), m.input());
    let shaft = m.torque().value() * m.speed().value() - 37.0;
    println!("{amps:.3} A at {:.3}, {:.1} W in, {shaft:.1} W out", s.re / s.abs(), s.re);
    assert!(
        (amps / 3.59 - 1.0).abs() < 0.01 && (s.re / s.abs() - 0.62).abs() < 0.005 && (shaft / 147.0 - 1.0).abs() < 0.01
    );
    // What goes in is the shaft's and the losses.
    let [copper, cage, _] = m.losses();
    assert!((s.re / (shaft + 37.0 + copper.value() + cage.value()) - 1.0).abs() < 1e-9);
}

/// The compressor's motor at standstill and at speed with its starting winding in, against the same circuit solved apart (numpy, a
/// 2 × 2 complex system): 48.4 A and 18.9 N·m at standstill, 18.9 A of it in the starting winding; 47.3 N·m at a slip of 0.3; and with its switch
/// welded, 44.4 A and 29.2 A at a slip of 0.05, where it should draw 16.1.
#[test]
fn a_starting_motor_is_its_circuit() {
    let mut rig = compressor();
    let m = rig.at(1.0);
    let [_, starting] = m.currents();
    let (i, t) = (m.current().value(), m.torque().value());
    assert!((i / 48.4 - 1.0).abs() < 2e-3 && (starting.value() / 18.9 - 1.0).abs() < 3e-3, "{i} A, {starting:?}");
    assert!((t / 18.9 - 1.0).abs() < 3e-3, "{t} N·m");
    rig.net.get_mut(rig.motor).unwrap().set_switch(Switch::Welded);
    let t = rig.at(0.3).torque().value();
    assert!((t / 47.3 - 1.0).abs() < 2e-3, "{t} N·m");
    let m = rig.at(0.05);
    let ([_, starting], i) = (m.currents(), m.current().value());
    assert!((i / 44.4 - 1.0).abs() < 2e-3 && (starting.value() / 29.2 - 1.0).abs() < 2e-3, "{i} A, {starting:?}");
    rig.net.get_mut(rig.motor).unwrap().set_switch(Switch::Works);
    let i = rig.at(0.05).current().value();
    assert!((i / 16.1 - 1.0).abs() < 3e-3, "{i} A");
}

/// It starts 5 N·m and runs up near synchronous speed. Its capacitor dried out it stands and hums, drawing its locked current; pushed
/// off either way it runs up that way.
#[test]
fn without_its_capacitor_it_hums_until_it_is_pushed() {
    let full = 50.0 * core::f64::consts::PI;
    let up = compressor().run(0.0, 5.0, 3.0);
    assert!((0.96 * full..full).contains(&up), "{up} rad/s");
    let dead = || {
        let mut rig = compressor();
        rig.net.get_mut(rig.motor).unwrap().set_capacitor(false);
        rig
    };
    let mut rig = dead();
    let stood = rig.run(0.0, 0.5, 3.0);
    let m = rig.net.get(rig.motor).unwrap();
    assert!(stood.abs() < 0.5 && m.current().value() > 50.0, "{stood} rad/s, {:?}", m.current());
    for way in [1.0, -1.0] {
        let went = way * dead().run(way * 30.0, 0.5, 6.0);
        assert!((0.96 * full..full).contains(&went), "pushed {way}: {went} rad/s");
    }
}

/// Two windings alike a quarter turn apart, the second behind a run capacitor of the reactance `2 R`, at the slip where each phase's impedance has its reactance equal
/// its resistance: the second's current then leads the first's by a right angle and matches it, so no field turns backwards. By hand: `Z = Z₁ + 2 Z_f = R (1 + j)`, each winding has `V / |Z|`,
/// the line `V / R` in step with its voltage, and the torque is `(p / ω) (2 I)² Re Z_f`.
#[test]
fn a_run_capacitor_does_away_with_the_backward_field() {
    let circuit = MotorCircuit {
        r1: Ohms::new(2.0),
        x1: Ohms::new(2.5),
        r2: Ohms::new(3.0),
        x2: Ohms::new(2.0),
        outer: None,
        xm: Ohms::new(60.0),
        rc: None,
        poles: 4,
        rated: RadiansPerSecond::new(314.159_265),
    };
    let phase = |slip: f64| {
        let rotor = Complex::new(3.0 / slip, 2.0);
        let magnetising = Complex::new(0.0, 60.0);
        let field = magnetising * rotor / (magnetising + rotor);
        (Complex::new(2.0, 2.5) + field, field)
    };
    // The lower of the slips where its reactance is its resistance.
    let (mut lo, mut hi) = (0.01, 0.2);
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        let (z, _) = phase(mid);
        if z.im > z.re { lo = mid } else { hi = mid }
    }
    let ((z, field), slip) = (phase(lo), lo);
    let starting = Starting {
        turns: 1.0,
        resistance: circuit.r1,
        reactance: circuit.x1,
        capacitor: Farads::new(100e-6),
        loss: Ohms::ZERO,
        switch: (0.75, 0.5),
    };
    let mut rig = Rig::new(230.0, 314.159_265, circuit, starting);
    rig.net.get_mut(rig.motor).unwrap().set_run(Some(Farads::new(1.0 / (314.159_265 * 2.0 * z.re))));
    let m = rig.at(slip);
    let each = 230.0 / z.abs();
    let [main, second] = m.currents().map(|i| i.value());
    let torque = 2.0 / 314.159_265 * 4.0 * each * each * 0.5 * field.re;
    println!(
        "slip {slip:.4}: {main:.4} and {second:.4} A, {each:.4} by hand; {:.4} N m, {torque:.4}",
        m.torque().value()
    );
    assert!((main / each - 1.0).abs() < 1e-6 && (second / each - 1.0).abs() < 1e-6);
    assert!((m.current().value() * z.re / 230.0 - 1.0).abs() < 1e-6 && m.input().im.abs() < 1e-6 * m.input().re);
    assert!((m.torque().value() / torque - 1.0).abs() < 1e-6);
}
