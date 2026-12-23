//! A tool, not a test: builds a seed's circuit keeping every part's handle, steps it, and at the step it fails
//! prints each node's potential and each part's own current, so an unconverged solve can be read rather than guessed
//! at. `KN_PROBE_SEED=<seed> cargo test --release -p kn-stress --lib probe -- --ignored --nocapture`.
use super::*;

#[test]
#[ignore = "a tool"]
fn probe() {
    let Ok(seed) = std::env::var("KN_PROBE_SEED").unwrap_or_default().parse::<u64>() else {
        println!("set KN_PROBE_SEED");
        return;
    };
    let drawn = draw(&mut Rng::new(seed));
    println!("seed {seed}: {} parts", drawn.parts.len());
    let settings = kn_net::Settings { linear: true, ..kn_net::Settings::default() };
    let mut net = Network::<f64>::new(settings);
    let nodes: Vec<Node> = (0..drawn.nodes).map(|_| net.node(Domain::Electric)).collect();
    let at = |i: usize| i.checked_sub(1).and_then(|k| nodes.get(k)).copied().unwrap_or(Node::REFERENCE);
    let mut switches = Vec::new();
    let (mut fuses, mut lamps, mut resistors, mut batteries) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for (k, part) in drawn.parts.iter().enumerate() {
        println!("  {k}: {part:?}");
        match *part {
            Part::Resistor([a, b], ohms) => {
                resistors.push((k, net.add(Resistor::new(at(a), at(b), Ohms::new(ohms)))));
            }
            Part::Battery([a, b], cells, r, ah) => {
                batteries.push((
                    k,
                    net.add(Battery::lead_acid(at(a), at(b), cells, Ohms::new(r), Coulombs::from_amp_hours(ah))),
                ));
            }
            Part::Diode([a, b]) => {
                net.add(Diode::rectifier(at(a), at(b)));
            }
            Part::Lamp([a, b], watts) => {
                lamps.push((k, net.add(Lamp::new(at(a), at(b), Volts::new(12.0), Watts::new(watts)))));
            }
            Part::Switch([a, b], closed) => {
                let mut s = Switch::new(at(a), at(b));
                s.closed = closed;
                switches.push(net.add(s));
            }
            Part::Fuse([a, b], amps) => {
                fuses.push((k, net.add(Fuse::blade(at(a), at(b), Amps::new(amps)))));
            }
            Part::Relay(t) => {
                net.add(Relay::automotive(t.map(at)));
            }
        }
    }
    let mut t = NetTrial { net, most: 0, switches, rng: Rng::new(drawn.switching) };
    for step in 0..super::super::STEPS {
        let fault = t.step(step);
        for (k, h) in &fuses {
            if let Some(f) = t.net.get(*h) {
                println!(
                    "    part {k} fuse: {:.3} A, blown {}, arcing {}",
                    f.current().value(),
                    f.blown(),
                    f.arcing().0
                );
            }
        }
        for (k, h) in &lamps {
            if let Some(l) = t.net.get(*h) {
                println!("    part {k} lamp: {:.3} A", l.current().value());
            }
        }
        for (k, h) in &resistors {
            if let Some(r) = t.net.get(*h) {
                println!("    part {k} resistor: {:.3} A", r.current().value());
            }
        }
        for (k, h) in &batteries {
            if let Some(b) = t.net.get(*h) {
                println!("    part {k} battery: {:.3} A", b.current().value());
            }
        }
        if let Err(e) = fault {
            println!("step {step}: {e}");
            let after: Vec<f64> = t.net.nodes().map(|n| t.net.potential(n)).collect();
            println!("  potentials: {after:?}");
            return;
        }
        println!("  step {step} ok");
    }
    println!("every invariant held");
}
