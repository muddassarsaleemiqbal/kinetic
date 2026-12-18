//! A train's brake distributor on a rig: a driver's relay valve holding a wagon's length of brake pipe from a main
//! reservoir, the distributor with its auxiliary and control reservoirs and an 8 L brake cylinder, against UIC 540 and
//! EN 15355's figures for a passenger (P) distributor.

use kn_net_core::{Domain, Handle, Network, Settings};
use kn_units::{CubicMeters, CubicMetersPerSecondPascal, Pascals, Seconds};

use super::close;
use crate::{AIR, Distributor, Graduation, Receiver, Relay, Walls};

const STEP: f64 = 1.0 / 240.0;

/// A P distributor for an 8 L cylinder: UIC 540's 3.8 bar at a 1.5 bar fall; its application and release chokes
/// sized by integrating the ISO 6358 law by hand for a 4 s fill to 95 % from a 150 L reservoir at 5 bar and a
/// 17.5 s release to 0.4 bar, the middles of UIC 540's windows; its charging check valve and control choke 2 nl/(s·bar)
/// (2e-9 m³/(s·Pa)).
fn graduation() -> Graduation {
    let c = CubicMetersPerSecondPascal::new;
    Graduation {
        ratio: 3.8 / 1.5,
        full: Pascals::new(3.8e5),
        chokes: [c(2.0e-9), c(2.0e-9), c(1.31e-8), c(5.79e-9)],
        critical: 0.35,
    }
}

struct Rig {
    net: Network<f64>,
    driver: Handle<Relay>,
    distributor: Handle<Distributor>,
    cylinder: Handle<Receiver>,
    t: f64,
}

impl Rig {
    /// Charged: main reservoir 1,000 L at 9 bar, pipe 11.3 L (32 mm × 14 m), auxiliary 150 L and control 9 L at 5 bar,
    /// the cylinder at the atmosphere; the air held at its surroundings' temperature.
    fn new() -> Self {
        let mut net = Network::<f64>::new(Settings::default());
        let ambient = kn_units::Kelvin::STANDARD_AMBIENT;
        let tank = |net: &mut Network<f64>, litres: f64, bar: f64| {
            let node = net.node(Domain::Pneumatic);
            let r = Receiver::new(node, CubicMeters::new(litres * 1e-3), AIR, Walls::Isothermal, ambient);
            (node, net.add(r.charged(Pascals::new(bar * 1e5))))
        };
        let (main, _) = tank(&mut net, 1000.0, 9.0);
        let (pipe, _) = tank(&mut net, 11.26, 5.0);
        let (auxiliary, _) = tank(&mut net, 150.0, 5.0);
        let (control, _) = tank(&mut net, 9.0, 5.0);
        let (brake, cylinder) = tank(&mut net, 8.0, 0.0);
        let wide = CubicMetersPerSecondPascal::new(1.0e-7);
        let mut relay = Relay::new(main, pipe, (wide, wide), 0.35);
        relay.set_target(Pascals::new(5.0e5));
        let driver = net.add(relay);
        let distributor = net.add(Distributor::new(pipe, auxiliary, brake, control, graduation()));
        Self { net, driver, distributor, cylinder, t: 0.0 }
    }

    /// Steps for `seconds` with the driver's valve set by `set` at each step's time from now, and returns the
    /// cylinder's gauge pressure after each step.
    fn run(&mut self, seconds: f64, set: impl Fn(f64) -> f64) -> Vec<(f64, f64)> {
        let start = self.t;
        let mut trace = Vec::new();
        while self.t - start < seconds - 1e-9 {
            let target = set(self.t - start);
            self.net.get_mut(self.driver).unwrap().set_target(Pascals::new(target));
            self.net.step(Seconds::new(STEP)).unwrap();
            self.t += STEP;
            trace.push((self.t - start, self.cylinder()));
        }
        trace
    }

    fn cylinder(&self) -> f64 {
        self.net.get(self.cylinder).unwrap().pressure().value()
    }

    fn applied(&self) -> bool {
        self.net.get(self.distributor).unwrap().applied()
    }
}

/// The pipe falling `fall` Pa evenly over `over` seconds from 5 bar, then held.
fn ramp(fall: f64, over: f64) -> impl Fn(f64) -> f64 {
    move |t: f64| 5.0e5 - fall * (t / over).min(1.0)
}

/// UIC 540 and EN 15355: a full service application, the pipe brought 1.5 bar down from 5 bar, gives the full 3.8 bar
/// ± 0.1 bar in the cylinder; half of it, 0.75 bar down, gives half, 1.9 bar (graduation; the same tolerance).
#[test]
fn a_distributor_graduates_its_brake_with_the_pipes_fall() {
    let mut rig = Rig::new();
    rig.run(20.0, ramp(0.75e5, 3.0));
    assert!(close(rig.cylinder(), 1.9e5, 0.1e5 / 1.9e5), "half service {} Pa", rig.cylinder());
    rig.run(20.0, |t| 4.25e5 - 0.75e5 * (t / 3.0).min(1.0));
    assert!((rig.cylinder() - 3.8e5).abs() <= 0.1e5, "full service {} Pa", rig.cylinder());
}

/// EN 15355's sensitivity and insensitivity: a fall of 0.6 bar in 6 s applies the brake; one of 0.3 bar in 60 s does
/// not (the cylinder stays under 0.1 bar).
#[test]
fn a_distributor_brakes_on_a_service_fall_and_not_on_a_slow_one() {
    let mut rig = Rig::new();
    rig.run(10.0, ramp(0.6e5, 6.0));
    assert!(rig.applied() && rig.cylinder() > 0.5e5, "a 0.6 bar fall in 6 s left {} Pa", rig.cylinder());
    let mut rig = Rig::new();
    let worst = rig.run(90.0, ramp(0.3e5, 60.0)).iter().map(|s| s.1).fold(0.0, f64::max);
    assert!(!rig.applied() && worst < 0.1e5, "a 0.3 bar fall in 60 s gave {worst} Pa");
}

/// UIC 540's P timings on an emergency: the pipe vented, the cylinder reaches 95 % of its full 3.8 bar (± 0.1 bar) in
/// 3 to 5 s; the pipe recharged to 5 bar, it falls back to 0.4 bar in 15 to 20 s.
#[test]
fn a_distributor_fills_and_releases_in_its_uic_times() {
    let mut rig = Rig::new();
    let trace = rig.run(30.0, |_| 0.0);
    let full = rig.cylinder();
    assert!((full - 3.8e5).abs() <= 0.1e5, "emergency {full} Pa");
    let filled = trace.iter().find(|s| s.1 >= 0.95 * full).map_or(f64::INFINITY, |s| s.0);
    assert!((3.0..=5.0).contains(&filled), "filled in {filled} s");
    let trace = rig.run(40.0, |_| 5.0e5);
    let released = trace.iter().find(|s| s.1 <= 0.4e5).map_or(f64::INFINITY, |s| s.0);
    assert!((15.0..=20.0).contains(&released), "released in {released} s");
    assert!(!rig.applied(), "still applied after the release");
}
