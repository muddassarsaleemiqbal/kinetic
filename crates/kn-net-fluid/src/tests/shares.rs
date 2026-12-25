//! A mass on oil that is shut in (`kn-net-core`, `network/shares.rs`; `docs/decisions.md` §1516): it swings as long at
//! 240 steps a second as at any other count, wherever the solver that steps it keeps its rate, and dies as fast as what leaks
//! past lets it.

use kn_net_core::{Domain, Handle, Network, Node, PortDrive, PortMotion, PortRates};
use kn_units::{CubicMeters, CubicMetersPerSecond, Kelvin, Meters, MetersPerSecond, Pascals, Seconds};

use crate::{AIR, AirSpring, BellowsSpec, Cylinder, HYDRAULIC_OIL, Leak, Pipe, Receiver, Walls};

/// A mass on a ram standing upright, stepped as a multibody solver steps one: its rate first, from the push at that rate,
/// then its place.
struct Mass {
    net: Network<f64>,
    ram: Handle<Cylinder>,
    kilograms: f64,
    at: f64,
    rate: f64,
}

/// The ram: 100 mm bore, 60 mm rod, a metre of stroke, standing half out, 3.5 cycles a second under 30 t.
const SIZE: [f64; 3] = [0.1, 0.06, 1.0];
const TONNES: f64 = 30_000.0;
const REACH: f64 = 0.5;

/// What eases it down without a swing, N·s/m: its critical damping.
const STILL: f64 = 1.3e6;

impl Mass {
    /// Its cap shut but for `leak`, m³/s at 100 bar; given 0.05 m/s upward from where it stands at rest.
    fn new(kilograms: f64, leak: f64) -> Self {
        let mut net = Network::default();
        let cap = net.node(Domain::Hydraulic);
        let [bore, rod, stroke] = SIZE.map(Meters::new);
        let ram = net.add(Cylinder::new(cap, Node::REFERENCE, bore, rod, stroke, HYDRAULIC_OIL));
        if leak > 0.0 {
            net.add(Leak::new(cap, Node::REFERENCE, CubicMetersPerSecond::new(leak), Pascals::from_bar(100.0)));
        }
        Self { net, ram, kilograms, at: REACH, rate: 0.0 }
    }

    fn sense(&mut self, rate: f64) {
        let motion = PortMotion::Sliding { travel: Meters::new(self.at), rate: MetersPerSecond::new(rate) };
        self.net.set_motion(self.ram, motion);
    }

    /// A step of `dt`, its rates kept as `rates` and the network told so if `told`, under `weight`, N, with `drag` on it, N·s/m.
    fn step(&mut self, dt: f64, (rates, told): (PortRates, bool), (weight, drag): (f64, f64)) {
        if told {
            self.net.set_rates(self.ram, rates);
        }
        self.sense(self.rate);
        self.net.solve(Seconds::new(dt)).unwrap();
        let Some(PortDrive::Force { force, damping }) = self.net.drive(self.ram) else { panic!("a ram pushes") };
        let (from, was) = (self.at, self.rate);
        let push = self.kilograms * self.rate + dt * (force.value() - weight);
        self.rate = push / (self.kilograms + dt * (damping.value() + drag));
        self.at += dt
            * match rates {
                PortRates::Between(_) => self.rate,
                PortRates::AtEnds => 0.5 * (was + self.rate),
            };
        self.sense((self.at - from) / dt);
        self.net.commit();
    }
}

/// The greatest speed over the first half second and over the last of `seconds`, let go on its oil at half its weight.
fn swings(hz: u32, rule: (PortRates, bool), leak: f64, seconds: u32) -> [f64; 2] {
    let mut m = Mass::new(TONNES, leak);
    let weight = TONNES * 9.81;
    // Its oil pressed by the whole weight, eased down on it, then half the weight taken off it.
    let steps = hz * seconds;
    for _ in 0..hz {
        m.step(1.0 / f64::from(hz), (rule.0, false), (weight, STILL));
    }
    let mut most = [0.0_f64; 2];
    for k in 0..steps {
        m.step(1.0 / f64::from(hz), rule, (0.5 * weight, 0.0));
        if k < hz / 2 {
            most[0] = most[0].max(m.rate.abs());
        }
        if k >= steps - hz / 2 {
            most[1] = most[1].max(m.rate.abs());
        }
    }
    most
}

#[test]
fn a_mass_on_shut_oil_swings_on_at_any_step() {
    for rule in [(PortRates::Between(1), true), (PortRates::AtEnds, true)] {
        let [first, last] = swings(240, rule, 0.0, 5);
        assert!(last < 1.01 * first && last > 0.9 * first, "{rule:?}: {first} m/s at first, {last} five seconds on");
    }
    // By the step's end's push alone most of it is gone by then.
    for rule in [(PortRates::Between(1), false), (PortRates::AtEnds, false)] {
        let [first, last] = swings(240, rule, 0.0, 5);
        assert!(last < 0.3 * first, "{rule:?}: {first} m/s at first, {last} five seconds on");
    }
}

#[test]
fn what_leaks_past_decides_how_long_it_swings() {
    for leak in [1e-4, 1e-3, 1e-2] {
        let [_, true_] = swings(7680, (PortRates::AtEnds, true), leak, 2);
        for rule in [(PortRates::Between(1), true), (PortRates::AtEnds, true)] {
            let [first, last] = swings(240, rule, leak, 2);
            assert!((last - true_).abs() < 0.03 * first, "{leak} m³/s, {rule:?}: {first}, {last} against {true_}");
        }
    }
}

/// However light what stands on it, the oil's push never throws it about.
#[test]
fn stiff_oil_holds_a_light_rod() {
    for kilograms in [1e-3, 1.0, 100.0] {
        for leak in [0.0, 1e-4, 1e-2] {
            for rates in [PortRates::Between(1), PortRates::AtEnds] {
                let mut m = Mass::new(kilograms, leak);
                let mut most = 0.0_f64;
                for _ in 0..2_000 {
                    m.step(1.0 / 240.0, (rates, true), (1_000.0, 0.0));
                    most = most.max(m.rate.abs());
                }
                assert!(most < 0.05 && m.rate.abs() < 0.02, "{kilograms} kg, {leak}, {rates:?}: {most} m/s");
            }
        }
    }
}

/// A load let go on oil pressed by 50 kN flies up with what the oil held, `F² x / 2 K A`, 80 J, and no more: its chamber goes from
/// stiff to hollow within the first step.
#[test]
fn a_load_let_go_takes_no_more_than_its_oil_held() {
    let force = 5e4;
    let area = 0.25 * core::f64::consts::PI * SIZE[0] * SIZE[0];
    let held = 0.5 * force * force * REACH / (HYDRAULIC_OIL.bulk_modulus.value() * area);
    for kilograms in [0.1, 3.5, 100.0, 1_000.0] {
        for rates in [PortRates::Between(1), PortRates::Between(2), PortRates::AtEnds] {
            let mut m = Mass::new(kilograms, 0.0);
            for _ in 0..240 {
                m.step(1.0 / 240.0, (rates, false), (force, STILL));
            }
            let mut most = 0.0_f64;
            for _ in 0..240 {
                m.step(1.0 / 240.0, (rates, true), (0.0, 0.0));
                most = most.max(0.5 * kilograms * m.rate * m.rate);
            }
            assert!(most < 1.1 * held, "{kilograms} kg, {rates:?}: {most} J of {held}");
        }
    }
}

/// Eight tonnes on a coach's air spring, alone and with its tank on a pipe: how deep it bounces in its first second and in its
/// fifth, stepped `hz` times a second.
fn bounces(hz: u32, tank: bool) -> [f64; 2] {
    let (spec, kilograms) = (BellowsSpec::COACH, 8_000.0);
    let mut net = Network::<f64>::default();
    let bar = Pascals::new(kilograms * 9.81 / spec.area.value());
    let cool = Kelvin::new(293.0).unwrap();
    let bag = net.node(Domain::Pneumatic);
    net.set_potential(bag, bar.value());
    if tank {
        let node = net.node(Domain::Pneumatic);
        net.set_potential(node, bar.value());
        net.add(Receiver::new(node, CubicMeters::new(0.027), AIR, Walls::Insulated, cool).charged(bar));
        net.add(Pipe::new(bag, node, (Meters::new(0.018), Meters::new(1.0)), AIR, cool));
    }
    let spring = net.add(AirSpring::new(bag, spec, AIR, Walls::Insulated, cool).charged(bar));
    let h = 1.0 / f64::from(hz);
    let (mut at, mut rate) = (spec.height.value(), 0.1);
    let mut depths = [[f64::MAX, f64::MIN]; 5];
    net.set_rates(spring, PortRates::Between(1));
    for step in 0..5 * hz {
        let motion = |at, rate| PortMotion::Sliding { travel: Meters::new(at), rate: MetersPerSecond::new(rate) };
        net.set_motion(spring, motion(at, rate));
        net.solve(Seconds::new(h)).unwrap();
        let Some(PortDrive::Force { force, damping }) = net.drive(spring) else { panic!("a spring pushes") };
        rate = (kilograms * rate + h * (force.value() - kilograms * 9.81)) / (kilograms + h * damping.value());
        at += h * rate;
        net.set_motion(spring, motion(at, rate));
        net.commit();
        let [lo, hi] = &mut depths[usize::try_from(step / hz).unwrap()];
        (*lo, *hi) = (lo.min(at), hi.max(at));
    }
    [0, 4].map(|second: usize| 0.5 * (depths[second][1] - depths[second][0]))
}

/// Shut in, the air gives back all it takes; through the pipe to its tank half the bounce is gone in four seconds, and at 240
/// steps a second as fast as at sixteen times that.
#[test]
fn a_coach_on_its_air_bounces_as_deep_at_any_step() {
    let [first, last] = bounces(240, false);
    assert!((last / first - 1.0).abs() < 0.01, "{first:.5} m, {last:.5} after four seconds");
    let [[a, b], [c, d]] = [240, 3840].map(|hz| bounces(hz, true));
    println!("{a:.5} m, then {b:.5}; finer {c:.5}, {d:.5}");
    assert!((a / c - 1.0).abs() < 0.01 && (b / d - 1.0).abs() < 0.03 && b < 0.6 * a, "{a:.5}, {b:.5}; {c:.5}, {d:.5}");
}
