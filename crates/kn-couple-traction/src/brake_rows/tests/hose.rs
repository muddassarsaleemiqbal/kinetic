//! Two 20 t wagons coupled by an AAR knuckle, each with a wagon's length of brake pipe (32 mm × 14 m, 11.3 L), a P
//! distributor (`kn-net-fluid`'s rig, its chokes sized for UIC 540's windows), a 150 L auxiliary and a 9 L control
//! reservoir and an 8 L cylinder, the pipes joined by their hoses and charged to 5 bar. Struck at 5 m/s the knuckle
//! shears (`coupler_rows`' knuckle case), the hoses part and both halves' pipes vent through their open 32 mm ends:
//! each cylinder reaches its full 3.8 bar (± 0.1 bar) and 95 % of it within UIC 540's 5 s of the break. Struck at
//! 3 m/s the knuckle holds, the hoses stay joined and neither wagon brakes.

use kn_math::DVec3;
use kn_net_core::{Domain, Handle, Network, Node, Settings};
use kn_net_fluid::{AIR, Distributor, Graduation, Pipe, Receiver, Walls};
use kn_physics::World;
use kn_rail::coupler::{Draft, Knuckle, TYPE_E};
use kn_units::{CubicMeters, CubicMetersPerSecondPascal, Kelvin, Meters, Newtons, NewtonsPerMeter, Pascals, Seconds};

use crate::{Coupler, Hitch, Hose};

const STEP: f64 = 1.0 / 240.0;

/// The open end of a 32 mm hose as an ideal nozzle: `ṁ = A p √(γ / (R T)) (2 / (γ + 1))^((γ + 1) / (2 (γ − 1)))`,
/// which is ISO 6358's `ρ₀ C p` at its reference temperature.
fn vent() -> CubicMetersPerSecondPascal {
    let area = core::f64::consts::PI * 0.032 * 0.032 / 4.0;
    let gamma: f64 = 1.4;
    let factor = libm::pow(2.0 / (gamma + 1.0), (gamma + 1.0) / (2.0 * (gamma - 1.0)));
    CubicMetersPerSecondPascal::new(area * libm::sqrt(gamma / (287.05 * 293.15)) * factor / 1.185)
}

fn graduation() -> Graduation {
    let c = CubicMetersPerSecondPascal::new;
    Graduation {
        ratio: 3.8 / 1.5,
        full: Pascals::new(3.8e5),
        chokes: [c(2.0e-9), c(2.0e-9), c(1.31e-8), c(5.79e-9)],
        critical: 0.35,
    }
}

/// A wagon's brake: its pipe's node and its cylinder.
fn wagon(net: &mut Network<f64>) -> (Node, Handle<Receiver>) {
    let ambient = Kelvin::STANDARD_AMBIENT;
    let mut tank = |litres: f64, bar: f64| {
        let node = net.node(Domain::Pneumatic);
        let r = Receiver::new(node, CubicMeters::new(litres * 1e-3), AIR, Walls::Isothermal, ambient);
        (node, net.add(r.charged(Pascals::new(bar * 1e5))))
    };
    let (pipe, _) = tank(11.26, 5.0);
    let (auxiliary, _) = tank(150.0, 5.0);
    let (control, _) = tank(9.0, 5.0);
    let (cylinder, held) = tank(8.0, 0.0);
    net.add(Distributor::new(pipe, auxiliary, cylinder, control, graduation()));
    (pipe, held)
}

/// Strikes the pair at `v` and runs 8 s: whether the hoses parted, each cylinder's pressure at the end, and the time
/// from the break to the slower cylinder's 95 % of its end.
fn strike(v: f64) -> (bool, [f64; 2], f64) {
    let (mut world, [a, b]): (World, _) = crate::coupler_rows::tests::vehicles::pair(v, STEP);
    let gear =
        Draft { preload: Newtons::new(100e3), solid: Newtons::new(2.0e6), stroke: Meters::new(0.082), returned: 0.30 };
    let knuckle = Knuckle { slack: Meters::new(0.025), gear, shear: TYPE_E };
    let ends = [Hitch { body: a, point: DVec3::X * 5.5 }, Hitch { body: b, point: DVec3::X * -5.5 }];
    let mut coupler =
        Coupler::new(&mut world, ends, knuckle, NewtonsPerMeter::new(210.0e9 * 0.15 * 0.12 / 0.6)).unwrap();
    let mut net = Network::<f64>::new(Settings::default());
    let (front, first) = wagon(&mut net);
    let (back, second) = wagon(&mut net);
    let size = (Meters::new(0.032), Meters::new(1.0));
    let pipe = net.add(Pipe::new(front, back, size, AIR, Kelvin::STANDARD_AMBIENT));
    let mut hose = Hose::new(&mut net, pipe, [front, back], vent());
    let (mut t, mut broke, mut trace) = (0.0, None, Vec::new());
    while t < 8.0 {
        assert!(coupler.prepare(&mut world));
        world.step();
        coupler.finish(&world);
        assert!(hose.follow(&coupler, &mut net));
        if hose.parted() && broke.is_none() {
            broke = Some(t);
        }
        net.step(Seconds::new(STEP)).unwrap();
        t += STEP;
        let p = |h| net.get(h).map_or(0.0, |r: &Receiver| r.pressure().value());
        trace.push((t, [p(first), p(second)]));
    }
    let end = trace.last().map_or([0.0; 2], |s| s.1);
    let filled = |k: usize| trace.iter().find(|s| s.1[k] >= 0.95 * end[k]).map_or(f64::INFINITY, |s| s.0);
    let slower = filled(0).max(filled(1)) - broke.unwrap_or(0.0);
    (hose.parted(), end, slower)
}

#[test]
fn a_sheared_knuckle_parts_the_hoses_and_brakes_both_halves() {
    let (parted, [one, two], filled) = strike(5.0);
    assert!(parted, "the hoses held");
    for p in [one, two] {
        assert!((p - 3.8e5).abs() <= 0.1e5, "a cylinder at {p} Pa");
    }
    assert!(filled <= 5.0, "filled {filled} s after the break");
    let (parted, cylinders, _) = strike(3.0);
    assert!(!parted, "the hoses parted at 3 m/s");
    assert!(cylinders.iter().all(|p| *p < 0.1e5), "a wagon braked: {cylinders:?}");
}
