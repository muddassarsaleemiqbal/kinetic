//! EM-06: the induction motor with its rotor's flux as a state (Kundur 1994 §7.2.4) through a voltage dip, a direct
//! start and a genset's block load, at 240 Hz against the same model written out from the book and stepped by RK4 at
//! 24 kHz, and at rest against Steinmetz's circuit.

use kn_math::Complex;
use kn_units::{Radians, RadiansPerSecond, VoltAmperes, Volts};

use crate::motor_tests::{AC04, DT, OMEGA, PHASE, bus, close, rate};
use crate::{Generator, InductionMotor};
use kn_net_core::{Domain, Handle, Network, PortDrive, PortMotion};

/// The rotor and fan's inertia, kg·m², and the fan: `starter_tests`' motor and load.
const INERTIA: f64 = 0.12;
fn fan(omega: f64) -> f64 {
    let full = rate(0.028).value();
    82.367 * (omega / full) * (omega / full)
}

/// The reference: AC-04's motor behind a supply's impedance, balanced, from the machine's own equations.
#[derive(Clone, Copy)]
struct Book {
    flux: Complex,
    omega: f64,
    /// The set's speed, rad/s (a stiff bus's stays at synchronous speed).
    set: f64,
}

/// What feeds it: the EMF a phase at the set's speed, its impedance, and the set's angular acceleration at a speed and
/// an electrical torque.
struct Feed<'a> {
    emf: &'a dyn Fn(f64) -> f64,
    behind: &'a dyn Fn(f64) -> Complex,
    set: &'a dyn Fn(f64, f64) -> f64,
}

impl Book {
    /// The stator current, the torque and the set's torque at this state.
    fn read(&self, feed: &Feed) -> (Complex, f64, f64) {
        let we = 2.0 * self.set;
        let [lm, l1, l2] = [28.0, 0.85, 0.85].map(|x| x / OMEGA);
        let lr = lm + l2;
        let transient = l1 + lm - lm * lm / lr;
        let z = Complex::new(0.35, we * transient) + (feed.behind)(self.set);
        let e = Complex::new(0.0, we * lm / lr) * self.flux;
        let emf = (feed.emf)(self.set);
        let i = (Complex::real(emf) - e) / z;
        // Two pole pairs; the set's torque is its air-gap power over its speed.
        (i, 6.0 * lm / lr * (self.flux.conj() * i).im, 3.0 * emf * i.re / self.set)
    }

    fn slope(&self, feed: &Feed) -> [f64; 4] {
        let (i, torque, set) = self.read(feed);
        let [lm, l2] = [28.0, 0.85].map(|x| x / OMEGA);
        let lr = lm + l2;
        let slip = 2.0 * (self.set - self.omega);
        let d = i.scale(0.30 * lm / lr) - Complex::new(0.30 / lr, slip) * self.flux;
        [d.re, d.im, (torque - fan(self.omega)) / INERTIA, (feed.set)(self.set, set)]
    }

    fn moved(&self, k: [f64; 4], h: f64) -> Self {
        let [a, b, c, d] = k.map(|x| x * h);
        Self { flux: self.flux + Complex::new(a, b), omega: self.omega + c, set: self.set + d }
    }

    /// One 240 Hz step, in a hundred.
    fn step(&mut self, feed: &Feed) {
        let h = DT.value() / 100.0;
        for _ in 0..100 {
            let k1 = self.slope(feed);
            let k2 = self.moved(k1, 0.5 * h).slope(feed);
            let k3 = self.moved(k2, 0.5 * h).slope(feed);
            let k4 = self.moved(k3, h).slope(feed);
            let k = core::array::from_fn(|n| (k1[n] + 2.0 * (k2[n] + k3[n]) + k4[n]) / 6.0);
            *self = self.moved(k, h);
        }
    }
}

/// One coupled step of shafts of `inertia` under `load`, as the multibody solver takes it (`starter_tests`' `spin`).
fn spin<const N: usize>(net: &mut Network<Complex>, shafts: &mut [Shaft; N]) {
    let turning = |w: f64| PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(w) };
    for s in shafts.iter() {
        s.port.motion(net, turning(s.omega));
    }
    net.solve(DT).unwrap();
    let h = DT.value();
    for s in shafts.iter_mut() {
        let Some(PortDrive::Torque { torque, damping }) = s.port.drive(net) else { panic!("no drive") };
        let next = (s.inertia * s.omega + h * (torque.value() + (s.push)(s.omega))) / (s.inertia + h * damping.value());
        s.port.motion(net, turning(0.5 * (s.omega + next)));
        s.omega = next;
    }
    net.commit();
}

#[derive(Clone, Copy)]
enum Port {
    Motor(Handle<InductionMotor>),
    Set(Handle<Generator>),
}

impl Port {
    fn motion(self, net: &mut Network<Complex>, m: PortMotion) {
        match self {
            Self::Motor(h) => net.set_motion(h, m),
            Self::Set(h) => net.set_motion(h, m),
        }
    }

    fn drive(self, net: &Network<Complex>) -> Option<PortDrive> {
        match self {
            Self::Motor(h) => net.drive(h),
            Self::Set(h) => net.drive(h),
        }
    }
}

struct Shaft {
    port: Port,
    omega: f64,
    inertia: f64,
    push: fn(f64) -> f64,
}

/// EM-06, the dip and the start: run up direct on line on a fan (its time to 95 % of full-load speed within 1 % of
/// the reference's), then its supply at 70 % for 150 ms and back. Through both the speed keeps within 2 % of
/// synchronous speed of the reference and the current within 2 % of the locked-rotor current. When the voltage returns the motor draws well over what Steinmetz's circuit would at that
/// slip: its flux has sunk with the dip.
#[test]
fn em06_a_motor_starts_and_rides_through_a_dip_as_the_book_steps_it() {
    let mut b = bus(PHASE, OMEGA);
    let n = b.net.node(Domain::Electric);
    let [x, y, z] = b.lines;
    let motor = InductionMotor::star([x, y, z, n], AC04);
    let m = b.net.add(motor.clone().with_rotor_flux());
    let mut steady = bus(PHASE, OMEGA);
    let n = steady.net.node(Domain::Electric);
    let quasi = steady.net.add(InductionMotor::star([steady.lines[0], steady.lines[1], steady.lines[2], n], AC04));
    let mut shafts = [Shaft { port: Port::Motor(m), omega: 0.0, inertia: INERTIA, push: |w| -fan(w) }];
    let mut book = Book { flux: Complex::ZERO, omega: 0.0, set: OMEGA / 2.0 };
    let (dip, back, end) = (720, 756, 960);
    let up = 0.95 * rate(0.028).value();
    let mut ran = [0.0_f64; 2];
    let mut worst = [0.0_f64; 2];
    let (mut surge, mut circuit) = (0.0_f64, 0.0_f64);
    for step in 0..end {
        let volts = if (dip..back).contains(&step) { 0.7 * PHASE } else { PHASE };
        b.net.get_mut(b.source).unwrap().set_balanced(Volts::new(volts), 0.0);
        steady.net.get_mut(steady.source).unwrap().set_balanced(Volts::new(volts), 0.0);
        let before = [shafts[0].omega, book.omega];
        spin(&mut b.net, &mut shafts);
        let feed = Feed { emf: &|_| volts, behind: &|_| Complex::new(1e-6, 1e-9 * OMEGA), set: &|_, _| 0.0 };
        book.step(&feed);
        for ((t, w0), w1) in ran.iter_mut().zip(before).zip([shafts[0].omega, book.omega]) {
            if w0 < up && w1 >= up && *t == 0.0 {
                *t = (f64::from(step) + (up - w0) / (w1 - w0)) * DT.value();
            }
        }
        let i = b.net.get(m).unwrap().currents()[0].value();
        worst[0] = worst[0].max((shafts[0].omega - book.omega).abs() / (OMEGA / 2.0));
        worst[1] = worst[1].max((i - book.read(&feed).0.abs()).abs() / 128.79);
        if step == back {
            surge = i;
            steady.net.set_motion(
                quasi,
                PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(shafts[0].omega) },
            );
            steady.net.step(DT).unwrap();
            circuit = steady.net.get(quasi).unwrap().currents()[0].value();
        }
    }
    println!("up in {ran:?} s; worst speed and current {worst:?}; on return {surge} A, circuit {circuit} A");
    assert!(close(ran[0], ran[1], 0.01), "up in {} s, the book {} s", ran[0], ran[1]);
    assert!(worst[0] < 0.02 && worst[1] < 0.02, "strayed {worst:?}");
    assert!(surge > 1.3 * circuit, "{surge} A on return against the circuit's {circuit} A");
    let motor = b.net.get(m).unwrap();
    assert!(close(motor.slip(), 0.028, 0.005) && close(motor.torque().value(), 82.367, 0.005), "not at full load");
    assert!(close(motor.currents()[0].value(), 22.052, 0.005), "{} A", motor.currents()[0].value());
}

/// EM-06, the block load: the same motor at rest switched onto a 100 kVA, four-pole set turning at 1,500 rpm (EMF in
/// proportion to speed behind X″ = 0.15 per unit, 1.5 kg·m², a governor's torque of 4 % droop). The set's and the
/// motor's speeds stay within 2 % of the reference's over the start.
#[test]
fn em06_a_genset_takes_the_motor_as_a_block_load() {
    const SET: f64 = 1.5;
    fn governor(w: f64) -> f64 {
        100e3 / (OMEGA / 2.0) * ((OMEGA / 2.0 - w) / (0.04 * OMEGA / 2.0)).clamp(0.0, 1.1)
    }
    let mut net = Network::<Complex>::default();
    let [x, y, z, star] = [0; 4].map(|_| net.node(Domain::Electric));
    let synchronous = RadiansPerSecond::new(OMEGA / 2.0);
    let (rating, line) = (VoltAmperes::new(100e3), Volts::new(400.0));
    let earth = kn_net_core::Node::REFERENCE;
    let g = net.add(Generator::new([x, y, z, earth], rating, line, 4, synchronous, 0.15, Volts::new(PHASE)));
    let m = net.add(InductionMotor::star([x, y, z, star], AC04).with_rotor_flux());
    let mut shafts = [
        Shaft { port: Port::Motor(m), omega: 0.0, inertia: INERTIA, push: |w| -fan(w) },
        Shaft { port: Port::Set(g), omega: OMEGA / 2.0, inertia: SET, push: governor },
    ];
    let mut book = Book { flux: Complex::ZERO, omega: 0.0, set: OMEGA / 2.0 };
    let reactance = 0.15 * 400.0 * 400.0 / 100e3;
    let feed = Feed {
        emf: &|w| PHASE * w / (OMEGA / 2.0),
        behind: &|w| Complex::new(0.15 * reactance, reactance * w / (OMEGA / 2.0)),
        set: &|w, torque| (governor(w) - torque) / SET,
    };
    let mut worst = [0.0_f64; 2];
    let mut lowest = f64::MAX;
    for _ in 0..720 {
        net.set_frequency(RadiansPerSecond::new(2.0 * shafts[1].omega));
        spin(&mut net, &mut shafts);
        book.step(&feed);
        worst[0] = worst[0].max((shafts[0].omega - book.omega).abs() / (OMEGA / 2.0));
        worst[1] = worst[1].max((shafts[1].omega - book.set).abs() / (OMEGA / 2.0));
        lowest = lowest.min(shafts[1].omega / (OMEGA / 2.0));
    }
    println!("worst motor and set {worst:?}; the set dipped to {lowest}");
    assert!(worst[0] < 0.02 && worst[1] < 0.02, "strayed {worst:?}");
    assert!(shafts[0].omega > 0.9 * OMEGA / 2.0, "the motor never ran up: {}", shafts[0].omega);
}
