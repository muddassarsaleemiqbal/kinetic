//! Hydraulics' special valves and tools against their own promises: the steering is served first, a joystick's pressure moves a spool, a
//! burst hose drops nothing, two pumps make one, a divider divides, a hammer keeps its maker's rows, and air in the oil gives.

#![expect(clippy::as_conversions, reason = "counts of steps and blows, far under 2^53")]

use kn_net_core::{Ctx, Domain, Element, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{
    CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Meters, MetersPerSecond, Pascals, Radians,
    RadiansPerSecond, Seconds, SquareMeters,
};

use super::actuate::slopes_hold;
use super::close;
use crate::{
    AirInOil, BreakerSpec, BurstValve, Check, Cylinder, DividerSpool, HYDRAULIC_OIL as OIL, HydraulicHammer, Joystick,
    Orifice, PilotCheck, PriorityValve, Pump, Reducer, Relief, SectionalValve, SpoolCaps, Unloader, Volume,
};

mod discs;
mod ends;
mod steering;

const DT: f64 = 1.0 / 240.0;
/// Litres a minute, m³/s.
const LPM: f64 = 1.0 / 6e4;

fn area(mm2: f64) -> SquareMeters {
    SquareMeters::new(mm2 * 1e-6)
}

fn litres(v: f64) -> CubicMeters {
    CubicMeters::new(v * 1e-3)
}

/// A pump that gives `lpm` at 1,500 r/min with no slip, on a shaft held at that speed.
fn pump(net: &mut Network<f64>, to: Node, lpm: f64) -> Handle<Pump> {
    let speed = 50.0 * core::f64::consts::PI;
    let d = CubicMetersPerRadian::new(lpm * LPM / speed);
    let h = net.add(Pump::new(Node::REFERENCE, to, d, 0.9, 0.0, Pascals::from_bar(200.0), speed));
    net.set_motion(h, PortMotion::Turning { angle: Radians::new(0.0), rate: RadiansPerSecond::new(speed) });
    h
}

/// A load that takes any flow within a bar of `bar`.
fn load(net: &mut Network<f64>, node: Node, bar: f64) -> Handle<Relief> {
    net.add(Relief::new(node, Node::REFERENCE, Pascals::from_bar(bar), CubicMetersPerSecond::new(bar)))
}

fn nodes<const N: usize>(net: &mut Network<f64>) -> [Node; N] {
    let made = [(); N].map(|()| net.node(Domain::Hydraulic));
    for node in made {
        net.add(Volume::new(node, litres(0.5), OIL));
    }
    made
}

fn run(net: &mut Network<f64>, seconds: f64) {
    for _ in 0..(seconds / DT) as usize {
        assert!(net.step(Seconds::new(DT)).unwrap().converged);
    }
}

/// 60 L/min, a steering unit that meters 0 to 60 of them as an orifice whose far side is its load, and a loader. With the wheel still all
/// goes to the loader; turned to take 40 at 14 bar over its load, it has them, whether the loader lifts with less or with more; asked for
/// more than there is, it takes all.
#[test]
fn the_steering_is_served_first() {
    let shares = |turned: f64, steers: f64, lifts: f64| {
        let mut net = Network::<f64>::default();
        let [p, cf, ef, ls] = nodes(&mut net);
        pump(&mut net, p, 60.0);
        let bar14 = Pascals::from_bar(14.0);
        let v = net.add(PriorityValve::new([p, cf, ef, ls], bar14, area(60.0), OIL));
        // What passes 40 L/min at 14 bar, and the steering unit's bleed that lets its signal down.
        let meter = 40.0 * LPM / (0.61 * (2.0 * 14e5 / OIL.density.value()).sqrt());
        net.add(Orifice::new(cf, ls, SquareMeters::new(turned * meter), OIL));
        if turned > 0.0 {
            load(&mut net, ls, steers);
        } else {
            net.add(Orifice::new(ls, Node::REFERENCE, area(0.5), OIL));
        }
        load(&mut net, ef, lifts);
        net.add(Relief::new(p, Node::REFERENCE, Pascals::from_bar(210.0), CubicMetersPerSecond::new(60.0 * LPM)));
        run(&mut net, 2.0);
        let [s, r] = net.get(v).unwrap().flows().map(|q| q.value() / LPM);
        println!("turned {turned}, steering {steers} bar, loader {lifts} bar: {s:.1} and {r:.1} L/min");
        (s, r)
    };
    let (s, r) = shares(0.0, 0.0, 120.0);
    assert!(s < 0.2 && r > 59.5);
    for (steers, lifts) in [(40.0, 150.0), (150.0, 40.0)] {
        let (s, r) = shares(1.0, steers, lifts);
        assert!(close(s, 40.0, 0.04) && close(s + r, 60.0, 0.01), "{s} {r}");
    }
    let (s, r) = shares(1.8, 100.0, 60.0);
    assert!(s > 59.0 && r < 1.0, "{s} {r}");
}

/// A lever in its play leaves the main spool centred, at half its travel puts it half way or so, and at its end all the way; and through
/// 10 m of thin line the spool gets there later.
#[test]
fn a_joystick_moves_a_spool_by_its_pilot_pressure() {
    let stick = Joystick::MACHINE;
    let place = |lever: f64, line: f64, seconds: f64| {
        let mut net = Network::<f64>::default();
        let t = Node::REFERENCE;
        let [supply, a, b, xa, xb] = nodes(&mut net);
        pump(&mut net, supply, 10.0);
        load(&mut net, supply, 30.0);
        let [pa, pb] = stick.asks(lever);
        for (out, cap, p) in [(a, xa, pa), (b, xb, pb)] {
            net.add(Reducer::new([supply, out, t], area(8.0), OIL).at(p));
            net.add(Orifice::new(out, cap, area(line), OIL));
        }
        let caps = net.add(SpoolCaps::new([xa, xb], litres(0.004), Pascals::from_bar(6.0), Pascals::from_bar(18.0)));
        run(&mut net, seconds);
        net.get(caps).unwrap().spool()
    };
    assert_eq!(place(0.05, 5.0, 1.0), 0.0);
    // 0.5 of its travel: 5.8 + 13.2 × 0.4/0.9 = 11.67 bar, less the reducer's half bar of band: (11.7 − 6)/12 = 0.47.
    let half = place(0.5, 5.0, 1.0);
    assert!((half - 0.47).abs() < 0.03, "{half}");
    assert!(close(place(-1.0, 5.0, 1.0), -1.0, 0.03));
    let (quick, late) = (place(1.0, 5.0, 0.1), place(1.0, 0.1, 0.1));
    println!("after 0.1 s: {quick:.2} through a wide line, {late:.2} through a thin one");
    assert!(quick > 0.9 && late < 0.5);
}

/// A cylinder that holds 8 t at 100 bar over its hose. A check holds it with no pilot; a tenth of the load's pressure in its pilot does not
/// lift its poppet, half does, and then it goes at the hole's own rate.
#[test]
fn a_pilot_check_holds_until_it_is_piloted() {
    let out = |pilot: f64| {
        let n = Node::REFERENCE;
        let mut v = PilotCheck::new([n; 3], 3.0, area(20.0), OIL);
        let ctx = Ctx { dt: Seconds::new(DT), omega: RadiansPerSecond::ZERO };
        for _ in 0..60 {
            v.commit(&ctx, &[2e5, 100e5, pilot * 1e5]);
        }
        slopes_hold("a pilot check", &v, &[[2e5, 100e5, pilot * 1e5], [40e5, 38e5, pilot * 1e5]]);
        -v.flow().value()
    };
    assert!(out(0.0) < 1e-8 && out(10.0) < 1e-8);
    let hand = 0.61 * 20e-6 * (2.0 * 98e5 / OIL.density.value()).sqrt();
    assert!(close(out(50.0), hand, 0.01));
}

/// Mass on a cylinder of 80 mm bore, its hose burst behind a valve that trips at 60 L/min: it stops within some centimetres, and without
/// the valve it falls.
#[test]
fn a_burst_hose_drops_nothing_past_its_valve() {
    let falls = |guarded: bool| {
        let mut net = Network::<f64>::default();
        let [cap, hose, rod] = nodes(&mut net);
        let (bore, mass, g) = (0.08, 4_000.0, 9.806_65);
        let ram = Cylinder::new(cap, rod, Meters::new(bore), Meters::new(0.045), Meters::new(1.0), OIL);
        let ram = net.add(ram);
        net.add(Orifice::new(rod, Node::REFERENCE, area(100.0), OIL));
        let valve = guarded.then(|| {
            let trip = CubicMetersPerSecond::new(60.0 * LPM);
            net.add(BurstValve::new([cap, hose], trip, Pascals::from_bar(4.0), OIL))
        });
        if !guarded {
            net.add(Orifice::new(cap, hose, area(100.0), OIL));
        }
        // The burst: the whole hose open to the air.
        let burst = net.add(Orifice::new(hose, Node::REFERENCE, area(0.0), OIL));
        let (mut x, mut v) = (0.5, 0.0);
        for k in 0..(3.0 / DT) as usize {
            if k == 240 {
                net.get_mut(burst).unwrap().set_area(area(120.0));
            }
            net.set_motion(ram, PortMotion::Sliding { travel: Meters::new(x), rate: MetersPerSecond::new(v) });
            assert!(net.solve(Seconds::new(DT)).unwrap().converged);
            let Some(PortDrive::Force { force, damping }) = net.drive(ram) else { panic!("a slider") };
            v = (mass * v + DT * (force.value() - mass * g)) / (mass + DT * damping.value());
            x += DT * v;
            net.set_motion(ram, PortMotion::Sliding { travel: Meters::new(x), rate: MetersPerSecond::new(v) });
            net.commit();
            if x < 0.0 {
                break;
            }
        }
        println!("guarded {guarded}: {:.3} m lower, {v:.3} m/s", 0.5 - x);
        (0.5 - x, v, valve.map(|v| net.get(v).unwrap().open()))
    };
    let (dropped, v, open) = falls(true);
    assert!(dropped < 0.05 && v.abs() < 1e-3 && open == Some(0.0), "{dropped} {v}");
    assert!(falls(false).0 > 0.49);
}

/// A log splitter's pump, 41 and 11 L/min in one: 52 against a light load; past 45 bar the large one idles at a few bar and the small one
/// pushes on alone, so the shaft takes 5.4 kW at 200 bar where both together would ask 20.
#[test]
fn a_two_stage_pump_is_quick_and_then_strong() {
    let works = |bar: f64| {
        let mut net = Network::<f64>::default();
        let [line, big] = nodes(&mut net);
        let pumps = [pump(&mut net, big, 41.0), pump(&mut net, line, 11.0)];
        let rated = CubicMetersPerSecond::new(41.0 * LPM);
        net.add(Check::new(big, line, Pascals::from_bar(0.3), rated));
        let [opens, shuts] = [45.0, 38.0].map(Pascals::from_bar);
        let u = net.add(Unloader::new([big, Node::REFERENCE, line], opens, shuts, area(60.0), OIL));
        let ram = load(&mut net, line, bar);
        run(&mut net, 2.0);
        let speed = 50.0 * core::f64::consts::PI;
        let watts: f64 = pumps.iter().map(|&p| net.get(p).unwrap().torque().value() * speed).sum();
        (net.get(ram).unwrap().flow().value() / LPM, watts, net.get(u).unwrap().unloads())
    };
    let (quick, _, lets) = works(20.0);
    assert!(close(quick, 52.0, 0.01) && !lets, "{quick}");
    let (hard, watts, lets) = works(200.0);
    println!("{hard:.1} L/min at 200 bar for {:.1} kW", watts / 1e3);
    assert!(close(hard, 11.0, 0.01) && lets && watts < 5_400.0, "{hard} {watts}");
}

/// 40 L/min to two legs, one at 30 bar and one at 150: within 5 % of 20 each, either way round.
#[test]
fn a_divider_divides_whatever_the_loads() {
    for (one, other) in [(30.0, 150.0), (150.0, 30.0), (80.0, 80.0)] {
        let mut net = Network::<f64>::default();
        let [p, a, b, la, lb] = nodes(&mut net);
        pump(&mut net, p, 40.0);
        for behind in [a, b] {
            net.add(Orifice::new(p, behind, area(11.0), OIL));
        }
        let spool = net.add(DividerSpool::new([a, b], [la, lb], area(40.0), OIL));
        load(&mut net, la, one);
        load(&mut net, lb, other);
        run(&mut net, 2.0);
        let q = net.get(spool).unwrap().flows().map(|q| q.value() / LPM);
        println!("{one} and {other} bar: {q:.2?} L/min");
        assert!(q.iter().all(|&q| close(q, 20.0, 0.05)));
    }
}

/// The float lets a weight down to rest at no pressure where lower holds it at the pump's; regeneration runs a rod out faster by the cap's
/// area over the rod's.
#[test]
fn a_fourth_position_floats_or_regenerates() {
    let (bore, rod) = (0.1, 0.07);
    let runs = |command: f64, seconds: f64| {
        let mut net = Network::<f64>::default();
        let t = Node::REFERENCE;
        let [p, a, b] = nodes(&mut net);
        pump(&mut net, p, 60.0);
        net.add(Relief::new(p, t, Pascals::from_bar(200.0), CubicMetersPerSecond::new(60.0 * LPM)));
        let ports = [p, t, p, t, a, b];
        let v = SectionalValve::new(ports, area(80.0), area(300.0), OIL);
        let mut v = if command < 0.0 { v.floating() } else { v.regenerative() };
        v.command = command;
        net.add(v);
        let ram = net.add(Cylinder::new(a, b, Meters::new(bore), Meters::new(rod), Meters::new(1.5), OIL));
        let (mut x, mut v, mass) = (0.7, 0.0, 200.0);
        for _ in 0..(seconds / DT) as usize {
            net.set_motion(ram, PortMotion::Sliding { travel: Meters::new(x), rate: MetersPerSecond::new(v) });
            assert!(net.solve(Seconds::new(DT)).unwrap().converged);
            let Some(PortDrive::Force { force, damping }) = net.drive(ram) else { panic!("a slider") };
            // The ground takes the weight at 0.6 m.
            let ground = if x < 0.6 { 1e6 * (0.6 - x) - 2e4 * v } else { 0.0 };
            v = (mass * v + DT * (force.value() - mass * 9.806_65 + ground)) / (mass + DT * damping.value());
            x += DT * v;
            net.set_motion(ram, PortMotion::Sliding { travel: Meters::new(x), rate: MetersPerSecond::new(v) });
            net.commit();
        }
        let held = net.get(ram).unwrap().pressures().map(|p| p.value() / 1e5);
        println!("command {command}: at {x:.3} m, {v:.3} m/s, {held:.1?} bar");
        (x, v, held)
    };
    let (lowered, _, [_, pushes]) = runs(-1.0, 6.0);
    assert!(lowered < 0.6 && pushes > 150.0);
    let (floats, _, rests) = runs(-2.0, 6.0);
    assert!((floats - 0.598).abs() < 0.002 && rests.iter().all(|p| p.abs() < 3.0), "{floats} {rests:?}");
    let q = 60.0 * LPM;
    let of = |d: f64| core::f64::consts::FRAC_PI_4 * d * d;
    let (plain, regenerates) = (runs(1.0, 1.0).1, runs(2.0, 1.0).1);
    assert!(close(plain, q / of(bore), 0.03) && close(regenerates, q / of(rod), 0.03), "{plain} {regenerates}");
}

/// Let go of at 100 bar in its port, a cylinder spool lets some drops a second by; the motor spool lets it go.
#[test]
fn a_cylinder_spool_shuts_its_ports() {
    let n = Node::REFERENCE;
    let out = |v: SectionalValve| {
        let ctx = Ctx { dt: Seconds::new(DT), omega: RadiansPerSecond::ZERO };
        let (mut flows, mut jac) = ([0.0; 6], [0.0; 36]);
        v.eval(&ctx, &[0.0, 0.0, 0.0, 0.0, 100e5, 0.0], &mut flows, &mut jac);
        flows[4] * 6e7
    };
    let v = || SectionalValve::new([n; 6], area(50.0), area(200.0), OIL);
    let (blocked, open) = (out(v().blocked()), out(v()));
    println!("{blocked:.0} mL/min shut, {open:.0} open");
    assert!((5.0..25.0).contains(&blocked) && open > 1e5);
}

/// Both makers' rows, at their least and their most flow: pressure and rate; and both ends hit as hard, to a tenth. A hammer off the work
/// takes nothing.
#[test]
fn a_breaker_keeps_its_makers_rows() {
    for spec in [BreakerSpec::HEAVY, BreakerSpec::LIGHT] {
        let mut blows = Vec::new();
        for k in 0..2 {
            let mut net = Network::<f64>::default();
            let [p] = nodes(&mut net);
            pump(&mut net, p, spec.flow[k].value() / LPM);
            let mut h = HydraulicHammer::new([p, Node::REFERENCE], spec);
            h.press(true);
            let h = net.add(h);
            run(&mut net, 10.0);
            let bar = net.potential(p) / 1e5;
            let h = net.get(h).unwrap();
            let (rate, energy) = (h.total() as f64 / 10.0, h.struck().1.value());
            println!(
                "{:.0} L/min: {bar:.0} bar, {rate:.1} blows a second of {energy:.0} J",
                spec.flow[k].value() / LPM
            );
            assert!(close(bar, spec.pressure[k].value() / 1e5, 0.02) && close(rate, spec.rate[k].value(), 0.03));
            blows.push(energy);
        }
        assert!(close(blows[0], blows[1], 0.1), "{blows:?}");
    }
    let mut net = Network::<f64>::default();
    let [p] = nodes(&mut net);
    load(&mut net, p, 200.0);
    pump(&mut net, p, 100.0);
    let h = net.add(HydraulicHammer::new([p, Node::REFERENCE], BreakerSpec::HEAVY));
    run(&mut net, 1.0);
    assert_eq!(net.get(h).unwrap().total(), 0);
}

/// Five hundredths of air in a litre make room for `50 (1 − (1/101)^{1/1.4})` = 48.2 mL to 100 bar besides the oil's own 10; clear oil takes 10.
/// A pump gives less by the air it draws. A mouth deep under oil draws none, one that is bare draws nothing else; a tank clears in minutes.
#[test]
fn air_makes_oil_give() {
    let takes = |air: f64| {
        let ctx = Ctx { dt: Seconds::new(1.0), omega: RadiansPerSecond::ZERO };
        let mut v = Volume::new(Node::REFERENCE, litres(1.0), OIL);
        v.set_air(air);
        slopes_hold("a volume", &v, &[[3e5], [-3e4], [80e5]]);
        let (mut flows, mut jac) = ([0.0], [0.0]);
        v.eval(&ctx, &[100e5], &mut flows, &mut jac);
        flows[0] * 1e6
    };
    let (clear, foamy) = (takes(0.0), takes(0.05));
    println!("to 100 bar: {clear:.1} mL clear, {foamy:.1} with a twentieth of air");
    assert!(close(clear, 10.0, 0.01) && close(foamy, 58.1, 0.01));
    let mut net = Network::<f64>::default();
    let [p] = nodes(&mut net);
    let gives = pump(&mut net, p, 60.0);
    load(&mut net, p, 50.0);
    net.get_mut(gives).unwrap().set_air(0.1);
    run(&mut net, 1.0);
    assert!(close(net.get(gives).unwrap().flow().value() / LPM, 54.0, 0.01));
    let (mouth, q) = (Meters::new(0.05), CubicMetersPerSecond::new(100.0 * LPM));
    let drawn = [0.3, 0.1, 0.05, 0.0].map(|h| AirInOil::drawn(Meters::new(h), mouth, q));
    println!("{drawn:.2?}");
    assert!(drawn[0] == 0.0 && drawn[1] < 0.3 && drawn[2] > drawn[1] && drawn[3] == 1.0);
    let mut tank = AirInOil::default();
    for _ in 0..60 {
        tank.step(litres(100.0), q * 0.1, Seconds::new(1.0));
    }
    let foamy = tank.share();
    for _ in 0..300 {
        tank.step(litres(100.0), CubicMetersPerSecond::ZERO, Seconds::new(1.0));
    }
    println!("{foamy:.3} after a minute of it, {:.4} five minutes on", tank.share());
    assert!(foamy > 0.05 && tank.share() < 0.06 * foamy);
}

/// Each valve's slopes are its flows', both sides of every knee.
#[test]
fn the_special_valves_slopes_are_their_flows() {
    let n = Node::REFERENCE;
    let priority = PriorityValve::new([n; 4], Pascals::from_bar(14.0), area(60.0), OIL);
    slopes_hold(
        "priority",
        &priority,
        &[[60e5, 54.3e5, 20e5, 40e5], [60e5, 40e5, 58e5, 40e5], [60e5, 58e5, 20e5, 40e5]],
    );
    let reducer = Reducer::new([n; 3], area(8.0), OIL).at(Pascals::from_bar(12.0));
    slopes_hold("reducer", &reducer, &[[30e5, 11.8e5, 0.0], [30e5, 12.2e5, 0.0], [30e5, 5e5, 0.0], [30e5, 20e5, 0.0]]);
    let caps = SpoolCaps::new([n; 2], litres(0.004), Pascals::from_bar(6.0), Pascals::from_bar(18.0));
    slopes_hold("caps", &caps, &[[12e5, 0.0], [2e5, 15e5], [4e5, 1e5]]);
    let divider = DividerSpool::new([n; 2], [n; 2], area(40.0), OIL);
    slopes_hold("divider", &divider, &[[60e5, 60.2e5, 20e5, 58e5], [60e5, 62e5, 20e5, 58e5]]);
    let mut hammer = HydraulicHammer::new([n; 2], BreakerSpec::HEAVY);
    hammer.press(true);
    slopes_hold("hammer", &hammer, &[[160e5, 5e5], [100e5, 1e5], [50e5, 1e5]]);
    let burst = BurstValve::new([n; 2], CubicMetersPerSecond::new(1e-3), Pascals::from_bar(4.0), OIL);
    slopes_hold("burst valve", &burst, &[[100e5, 98e5], [90e5, 98e5]]);
}
