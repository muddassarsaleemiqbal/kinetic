//! A rack's supply through a mains failure, down to its battery's end, and overloaded.

use core::f64::consts::TAU;

use kn_math::Complex;
use kn_net_core::{Domain, Handle, Network, Node, Norton, NortonEquivalent};
use kn_units::Seconds;

use super::{Ups, UpsSpec, UpsState};

const DT: f64 = 1.0 / 240.0;

struct Bench {
    net: Network<Complex>,
    mains: Handle<Norton<Complex>>,
    load: Handle<Norton<Complex>>,
    ups: Ups,
    time: f64,
    /// The mains' voltage, a share of 230 V, and frequency, Hz.
    volts: f64,
    hertz: f64,
}

/// A supply on mains of 0.3 Ω with `watts` at its output, the network's frame at 50 Hz.
fn bench(watts: f64) -> Bench {
    let mut net = Network::<Complex>::default();
    net.set_frequency(kn_units::RadiansPerSecond::new(50.0 * TAU));
    let t = Node::REFERENCE;
    let [input, output] = [(); 2].map(|()| net.node(Domain::Electric));
    let (mains, load) = (net.add(Norton::new(&[input, t])), net.add(Norton::new(&[output, t])));
    let ups = Ups::new(&mut net, UpsSpec::RACK, [input, t], [output, t]);
    let mut b = Bench { net, mains, load, ups, time: 0.0, volts: 1.0, hertz: 50.0 };
    b.takes(watts);
    b
}

impl Bench {
    fn takes(&mut self, watts: f64) {
        let y = Complex::real(watts / (230.0 * 230.0));
        self.net.get_mut(self.load).unwrap().set(NortonEquivalent::two_terminal(y, Complex::ZERO));
    }

    fn step(&mut self) {
        let frame = (50.0 * TAU * self.time, 50.0 * TAU);
        let emf = Complex::polar(230.0 * self.volts, (self.hertz - 50.0) * TAU * self.time + 0.7);
        self.net.get_mut(self.mains).unwrap().set(NortonEquivalent::thevenin(emf, Complex::real(0.3)).unwrap());
        self.ups.before(&mut self.net, frame);
        self.net.step(Seconds::new(DT)).unwrap();
        self.ups.after(&self.net, frame, Seconds::new(DT));
        self.time += DT;
    }

    fn run(&mut self, seconds: f64) -> f64 {
        let (end, mut least) = (self.time + seconds, f64::MAX);
        while self.time < end - 0.5 * DT {
            self.step();
            least = least.min(self.ups.reading().output);
        }
        least
    }
}

/// 2 kW: it draws 2 kW over both efficiencies and its own 60 W. The mains gone, its load never sees it, and by hand its battery lasts
/// `9 Ah × 93 V / 2,165 W` = 23 minutes; then the load is dark until the mains are back, and the battery charges at 0.9 A.
#[test]
fn a_rack_rides_a_failure_on_its_battery() {
    let mut b = bench(2_000.0);
    assert!(b.run(5.0) > 0.97);
    let r = b.ups.reading();
    let hand = (r.watts / 0.95 + 60.0) / 0.96;
    println!("{r:?}");
    assert!((r.draws / hand - 1.0).abs() < 0.02 && r.state == UpsState::Mains);
    b.volts = 0.0;
    assert!(b.run(60.0) > 0.97 && b.ups.reading().state == UpsState::Battery);
    while b.ups.reading().state == UpsState::Battery {
        b.step();
    }
    let minutes = (b.time - 5.0) / 60.0;
    println!("flat after {minutes:.1} minutes: {:?}", b.ups.reading());
    assert!((20.0..24.5).contains(&minutes) && b.ups.reading().state == UpsState::Flat);
    b.run(1.0);
    assert!(b.ups.reading().output < 1e-6);
    b.volts = 1.0;
    b.run(1.0);
    let low = b.ups.reading().charge;
    b.run(600.0);
    let r = b.ups.reading();
    println!("charging: {r:?}");
    assert!(
        r.output > 0.97 && ((r.charge - low) * 60.0 - 1.0).abs() < 0.05,
        "a tenth of its hours in ten minutes is a sixtieth"
    );
}

/// It rides a poor supply without its battery, follows mains that run at 50.4 Hz, and lets go of mains at 53 Hz too fast to follow without its
/// output slipping: its phase never jumps.
#[test]
fn it_follows_its_mains() {
    let mut b = bench(1_000.0);
    b.volts = 0.85;
    b.hertz = 50.4;
    b.run(10.0);
    let r = b.ups.reading();
    assert!(r.state == UpsState::Mains && r.charge > 0.999, "{r:?}");
    let phases = |b: &Bench| {
        let at = |h| super::drop(b.net.get(h).unwrap()).arg();
        (at(b.ups.output), at(b.ups.input))
    };
    let (out, mains) = phases(&b);
    println!("{out:.3} rad for {mains:.3}");
    assert!(super::turn(out - mains).abs() < 0.03);
    b.hertz = 53.0;
    let mut last = phases(&b).0;
    for _ in 0..480 {
        b.step();
        let now = phases(&b).0;
        assert!(super::turn(now - last).abs() < 0.03);
        last = now;
    }
}

/// 3.5 kW on 3 kVA stops it after some half a minute; 6 kW at once. It stays stopped until it is reset.
#[test]
fn an_overload_stops_it() {
    for (watts, least, most) in [(3_500.0, 25.0, 35.0), (6_000.0, 0.05, 0.3)] {
        let mut b = bench(watts);
        while b.ups.reading().state != UpsState::Tripped && b.time < 60.0 {
            b.step();
        }
        println!("{watts} W: {:.2} s", b.time);
        assert!((least..most).contains(&b.time));
        b.takes(1_000.0);
        assert!(b.run(2.0) < 1e-6);
        b.ups.reset();
        b.run(0.1);
        assert!(b.ups.reading().output > 0.97);
    }
}
