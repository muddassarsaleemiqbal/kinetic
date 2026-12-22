//! What compressed air drives: a cylinder's and a brake chamber's moving volumes, the valves that make a truck's brakes
//! quick, and the water the air carries.

use kn_net_core::{Ctx, Domain, Element, Network, Node, PortMotion};
use kn_units::{
    CubicMeters, CubicMetersPerSecondPascal, Kelvin, Kilograms, Meters, MetersPerSecond, Pascals, RadiansPerSecond,
    Seconds,
};

use super::close;
use crate::{
    AIR, ATMOSPHERE, BrakeChamber, Diaphragm, GasCheck, GasCylinder, Moisture, PilotRelay, QuickRelease, Receiver,
    Valve, Walls, mixing_ratio, saturation,
};

pub(super) const AMBIENT: Kelvin = Kelvin::STANDARD_AMBIENT;
pub(super) const DT: f64 = 1.0 / 240.0;

pub(super) fn sonic(c: f64) -> CubicMetersPerSecondPascal {
    CubicMetersPerSecondPascal::new(c)
}

fn ctx() -> Ctx {
    Ctx { dt: Seconds::new(DT), omega: RadiansPerSecond::ZERO }
}

pub(super) fn charged(node: Node, litres: f64, bar: f64) -> Receiver {
    Receiver::new(node, CubicMeters::new(litres * 1e-3), AIR, Walls::Isothermal, AMBIENT)
        .charged(Pascals::from_bar(bar))
}

/// Steps `net` for `seconds`, every step converged.
pub(super) fn run(net: &mut Network<f64>, seconds: f64) {
    let mut left = (seconds / DT).round();
    while left > 0.0 {
        assert!(net.step(Seconds::new(DT)).unwrap().converged);
        left -= 1.0;
    }
}

/// Every slope an element gives Newton's method is its flows' own, against a central difference, to 1e-6 of the largest.
pub(super) fn slopes_hold<const N: usize>(name: &str, element: &impl Element<f64>, points: &[[f64; N]]) {
    let eval = |v: &[f64; N]| {
        let (mut flows, mut jac) = (vec![0.0; N], vec![0.0; N * N]);
        element.eval(&ctx(), v, &mut flows, &mut jac);
        (flows, jac)
    };
    for v in points {
        let (flows, jac) = eval(v);
        let most = jac.iter().fold(0.0_f64, |m, g| m.max(g.abs()));
        assert!(N == 1 || flows.len() == N, "{name}");
        for k in 0..N {
            let (mut up, mut down) = (*v, *v);
            up[k] += 1.0;
            down[k] -= 1.0;
            let (up, down) = (eval(&up).0, eval(&down).0);
            for i in 0..N {
                let numeric = (up[i] - down[i]) / 2.0;
                let given = jac[i * N + k];
                assert!((given - numeric).abs() <= 1e-6 * most, "{name} at {v:?}, ({i}, {k}): {given} for {numeric}");
            }
        }
    }
}

#[test]
fn the_air_brakes_slopes_are_their_flows() {
    let earth = Node::REFERENCE;
    let ports = (sonic(1.9e-7), sonic(3.6e-7));
    let relay = PilotRelay::new([earth; 3], ports, 0.35, Pascals::new(2e4));
    // Feeding wide open and lapping, held, exhausting in the band, and released.
    let held = [[6e5, 1e5, 5e5, 0.0], [6e5, 4.78e5, 5e5, 0.0], [6e5, 4.83e5, 5e5, 0.0], [6e5, 4e5, 1e4, 0.0]];
    slopes_hold("a relay", &relay, &held);
    let quick = QuickRelease::new(earth, earth, ports, 0.35, Pascals::new(1e4));
    slopes_hold("a quick release", &quick, &[[5e5, 3e5, 0.0], [4e5, 4.12e5, 0.0], [1e5, 4e5, 0.0], [4e5, 4.05e5, 0.0]]);
    slopes_hold("a check valve", &GasCheck::new(earth, earth, ports.0, 0.35), &[[5e5, 4e5], [4e5, 5e5]]);
    // Behind each kind of wall: held by its spring, crossing the clearance, on the drum, and on its stop.
    for walls in [Walls::Isothermal, Walls::Insulated] {
        let brake = BrakeChamber::new(earth, Diaphragm::of_type(30.0), AIR, walls, AMBIENT);
        slopes_hold("a brake chamber", &brake, &[[1e4], [2.5e4], [5e5], [5e6]]);
    }
}

/// A sealed cylinder behind insulated walls, its rod pushed in over a second: the cap end follows `p Vᵞ` and its
/// temperature `T V^(γ−1)`, within half a percent of either at 240 steps a second, and its work is the air's energy.
#[test]
fn squeezed_air_heats_as_an_adiabat() {
    let mut net = Network::<f64>::default();
    let [cap, rod] = [(); 2].map(|()| net.node(Domain::Pneumatic));
    let sizes = [Meters::new(0.063), Meters::new(0.020), Meters::new(0.5)];
    let k = net.add(GasCylinder::new([cap, rod], sizes, AIR, Walls::Insulated, AMBIENT));
    let motion = |x, v| PortMotion::Sliding { travel: Meters::new(x), rate: MetersPerSecond::new(v) };
    let (start, end) = (0.4, 0.1);
    let v = end - start;
    net.set_motion(k, motion(start, 0.0));
    run(&mut net, 0.1);
    let mut work = 0.0;
    for n in 1..=240 {
        net.set_motion(k, motion(start + v * f64::from(n) * DT, v));
        assert!(net.step(Seconds::new(DT)).unwrap().converged);
        work -= net.get(k).unwrap().force().value() * v * DT;
    }
    let c = net.get(k).unwrap();
    let [area, ring] = c.areas().map(|a| a.value());
    let dead = 0.05 * area * 0.5 + 1e-6;
    let atmosphere = ATMOSPHERE.value();
    let mut energy = 0.0;
    for (e, (area, from, to)) in [(area, start, end), (ring, 0.5 - start, 0.5 - end)].into_iter().enumerate() {
        let (v0, v1) = (dead + area * from, dead + area * to);
        let p = c.pressures()[e].value() + atmosphere;
        let kelvin = c.temperatures()[e].unwrap().value();
        assert!(close(p, atmosphere * (v0 / v1).powf(1.4), 5e-3), "chamber {e}: {p} Pa");
        assert!(close(kelvin, AMBIENT.value() * (v0 / v1).powf(0.4), 5e-3), "chamber {e}: {kelvin} K");
        // The rod's work is on the gauge pressures: the atmosphere does the rest on the rod end's face.
        energy += 2.5 * (p * v1 - atmosphere * v0) + atmosphere * (v1 - v0);
    }
    assert!(close(work, energy, 5e-3), "{work} J pushed in, {energy} J found");
}

/// Air let from a reservoir into a cylinder, a brake chamber and back out again is neither made nor lost: what the
/// reservoir gives up is what they hold, to a billionth, however far the rods have moved.
#[test]
fn a_moving_volume_makes_no_air() {
    let mut net = Network::<f64>::default();
    let [tank, node] = [(); 2].map(|()| net.node(Domain::Pneumatic));
    let reservoir = net.add(charged(tank, 20.0, 7.0));
    let feed = net.add(Valve::new(tank, node, sonic(1.0e-7), 0.35));
    let sizes = [Meters::new(0.063), Meters::new(0.020), Meters::new(0.5)];
    let ram = net.add(GasCylinder::new([node, Node::REFERENCE], sizes, AIR, Walls::Insulated, AMBIENT));
    let brake = net.add(BrakeChamber::new(node, Diaphragm::of_type(24.0), AIR, Walls::Insulated, AMBIENT));
    let held = |net: &Network<f64>| {
        (net.get(ram).unwrap().air()[0] + net.get(brake).unwrap().air() + net.get(reservoir).unwrap().mass()).value()
    };
    let motion = |x, v| PortMotion::Sliding { travel: Meters::new(x), rate: MetersPerSecond::new(v) };
    net.set_motion(ram, motion(0.2, 0.0));
    let before = held(&net);
    let mut x = 0.2;
    for n in 0..480 {
        let v = 0.4 * (f64::from(n) * 0.05).sin();
        x += v * DT;
        net.set_motion(ram, motion(x, v));
        assert!(net.step(Seconds::new(DT)).unwrap().converged);
    }
    assert!(net.get(brake).unwrap().push().value() > 5e3, "the chamber took air");
    assert!(close(held(&net), before, 1e-9), "{} kg of {before}", held(&net));
    assert!(net.get(feed).is_some());
}

/// A type 30 chamber's stroke and push at 100 psi, by hand: 13,345 N on its diaphragm, 625 of them its spring's across
/// the 25 mm of clearance, the rest at 763 N/mm: 41.67 mm and 12.50 kN. A lining worn 45 mm out of adjustment puts its
/// rod on its stop, with nothing left for the drum.
#[test]
fn a_brake_chamber_strokes_to_its_balance() {
    let mut net = Network::<f64>::default();
    let node = net.node(Domain::Pneumatic);
    net.add(charged(node, 2e4, 6.894_757));
    let brake = net.add(BrakeChamber::new(node, Diaphragm::of_type(30.0), AIR, Walls::Isothermal, AMBIENT));
    run(&mut net, 0.1);
    let b = net.get(brake).unwrap();
    assert!(close(b.stroke().value(), 41.67e-3, 1e-3), "{:?}", b.stroke());
    assert!(close(b.push().value(), 12.50e3, 1e-3), "{:?}", b.push());
    net.get_mut(brake).unwrap().set_clearance(Meters::new(0.070));
    run(&mut net, 0.1);
    let b = net.get(brake).unwrap();
    assert!(close(b.stroke().value(), 0.064, 1e-9) && b.push().value() == 0.0, "{b:?}");
}

/// The time a type 30 chamber at 95 psi takes to 5 psi when its foot valve opens the 7 m line it is on, the line
/// straight to it or by a quick-release valve beside it.
fn release(quick: bool) -> f64 {
    let mut net = Network::<f64>::default();
    let [foot, end, brake] = [(); 3].map(|()| net.node(Domain::Pneumatic));
    let bar = 95.0 * 0.068_947_57;
    let hose = (Meters::new(0.010), Meters::new(7.0));
    for node in [foot, end] {
        net.add(charged(node, 0.275, bar));
    }
    net.add(crate::Pipe::new(foot, end, hose, AIR, AMBIENT));
    if quick {
        net.add(QuickRelease::new(end, brake, (sonic(1.1e-7), sonic(2.0e-7)), 0.35, Pascals::new(1e4)));
    } else {
        net.add(Valve::new(end, brake, sonic(1.1e-7), 0.35));
    }
    net.add(charged(brake, 0.01, bar));
    let chamber = net.add(BrakeChamber::new(brake, Diaphragm::of_type(30.0), AIR, Walls::Isothermal, AMBIENT));
    run(&mut net, 1.0);
    net.add(Valve::new(foot, Node::REFERENCE, sonic(2.2e-7), 0.35));
    for n in 1..2400 {
        run(&mut net, DT);
        if net.get(chamber).unwrap().pressure().value() < 5.0 * 6_894.757 {
            return f64::from(n) * DT;
        }
    }
    f64::INFINITY
}

/// A quick-release valve empties its chamber beside it, in under half the time the line back to the foot valve takes.
#[test]
fn a_quick_release_beats_the_line_back() {
    let (quick, line) = (release(true), release(false));
    assert!(quick < 0.5 * line, "{quick} s against {line} s");
}

/// A relay holds its delivery at its pilot's pressure less its crack, passes the pilot line no air, and lets the brakes
/// off with it; a check valve keeps a reservoir its air when what feeds it empties.
#[test]
fn a_relay_follows_its_pilot_and_a_check_holds() {
    let mut net = Network::<f64>::default();
    let [tank, pilot, brake, lost] = [(); 4].map(|()| net.node(Domain::Pneumatic));
    let reservoir = net.add(charged(tank, 60.0, 7.0));
    let line = net.add(charged(pilot, 0.3, 4.0));
    let ports = (sonic(1.9e-7), sonic(3.6e-7));
    net.add(PilotRelay::new([tank, brake, pilot], ports, 0.35, Pascals::from_bar(0.28)));
    let chamber = net.add(BrakeChamber::new(brake, Diaphragm::of_type(30.0), AIR, Walls::Isothermal, AMBIENT));
    net.add(charged(lost, 1.0, 0.0));
    let check = net.add(GasCheck::new(lost, tank, sonic(1e-7), 0.35));
    run(&mut net, 1.0);
    let at = |net: &Network<f64>| net.get(chamber).unwrap().pressure().to_bar();
    // Lapped within its poppets' band under the balance.
    assert!((3.67..=3.72).contains(&at(&net)), "{} bar", at(&net));
    assert!(close(net.get(line).unwrap().pressure().to_bar(), 4.0, 1e-9), "the pilot passed air");
    assert_eq!(net.get(check).unwrap().flow().value(), 0.0);
    assert!(net.get(reservoir).unwrap().pressure().to_bar() > 6.5);
    net.add(Valve::new(pilot, Node::REFERENCE, sonic(1e-7), 0.35));
    run(&mut net, 1.0);
    assert!(at(&net) < 0.3, "{} bar", at(&net));
}

/// Water is neither made nor lost as air is squeezed, cooled and let go: what came in is what left, what the air holds
/// and what lies in it; and warmed at the same pressure the air takes its water up again.
#[test]
fn a_receivers_water_adds_up() {
    let (cool, warm) = (Kelvin::new(293.15).unwrap(), Kelvin::new(330.0).unwrap());
    let high = Pascals::new(8e5);
    let (held, flow) = (Kilograms::new(0.95), Kilograms::new(5e-3));
    let mut water = Moisture::new(held, 0.0);
    let total = |w: &Moisture| w.vapour().value() + w.liquid().value();
    let mut left = 0.0;
    for _ in 0..600 {
        let before = total(&water);
        water.step((flow, 0.0139), (flow, held), high, cool);
        left += before + 0.0139 * flow.value() - total(&water);
    }
    assert!(close(total(&water) + left, 600.0 * 0.0139 * flow.value(), 1e-12));
    assert!(close(water.vapour().value() / held.value(), mixing_ratio(saturation(cool), high), 1e-12));
    let wet = water.liquid().value();
    assert!(wet > 0.0);
    let before = total(&water);
    water.step((Kilograms::ZERO, 0.0), (Kilograms::ZERO, held), high, warm);
    assert!(water.liquid().value() < wet && close(total(&water), before, 1e-12), "{water:?}");
    let drained = water.drain();
    assert!(drained.value() >= 0.0 && water.liquid() == Kilograms::ZERO);
}
