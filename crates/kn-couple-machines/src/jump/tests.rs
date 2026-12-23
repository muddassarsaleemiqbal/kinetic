//! Leads by hand sums.

use kn_net_core::Domain;

use super::*;

/// 12 V across 0.02 Ω and a pair of 10 mm² leads of 3 m, each 5.17 mΩ of copper and 2 of clamps: 12 / 0.0343 = 349 A, 5.0 V of it lost in them; the copper gains
/// `i² ρ / (A² c)` = 6.1 K in the first second. The 25 mm² pair of 3.5 m lose 2.7 V.
#[test]
fn thin_leads_lose_volts_and_heat() {
    let cold = Kelvin::new(293.15).unwrap();
    let run = |spec: LeadSpec, seconds: usize| {
        let mut net = Network::<f64>::default();
        let [plus, to] = [net.node(Domain::Electric), net.node(Domain::Electric)];
        net.add(kn_net_dc::Battery::lead_acid(
            plus,
            Node::REFERENCE,
            6,
            Ohms::new(1e-6),
            kn_units::Coulombs::from_amp_hours(1e6),
        ));
        net.add(Resistor::new(to, Node::REFERENCE, Ohms::new(0.02)));
        let mut leads = Leads::new(&mut net, [plus, Node::REFERENCE], [to, Node::REFERENCE], cold);
        leads.clip(&mut net, spec, Clipped::Rightly);
        let dt = Seconds::new(0.01);
        for _ in 0..100 * seconds {
            net.step(dt).unwrap();
            leads.step(&mut net, dt);
        }
        (leads.current(&net).value(), leads.copper().value() - 293.15, leads.ran())
    };
    // Both leads to one earth: the black one carries nothing, so one lead's 7.17 mΩ and the starter's 20.
    let volts = 6.0 * 2.12;
    let (amps, warmer, _) = run(LeadSpec::THIN, 1);
    let first = volts / 0.02717;
    assert!((amps / first - 1.0).abs() < 0.02, "{amps} of {first}");
    let gains = first * first * 1.7241e-8 / (1e-10 * TAKES);
    assert!((warmer / gains - 1.0).abs() < 0.05, "{warmer} of {gains}");
    // Half a minute of it and their jackets run; a stout pair's do not.
    assert!(run(LeadSpec::THIN, 30).2 && !run(LeadSpec::STOUT, 30).2);
}

/// A battery overcharged at 10.8 cell-amperes gives 4.5 L of hydrogen an hour: a spark lights it 8 cm from its vents and not at the block; at rest none is near. A full
/// battery's 12.7 V against a flat one's 11.6 sparks, and against one as full it does not.
#[test]
fn the_last_clamp_belongs_on_the_block() {
    let far = reach(CubicMetersPerSecond::new(4.5e-3 / 3_600.0)).value();
    assert!((far - 0.0815).abs() < 1e-3, "{far}");
    assert!(reach(CubicMetersPerSecond::new(0.0)).value() <= 0.0);
    assert!(strikes(Volts::new(1.1)) && !strikes(Volts::new(0.1)));
}
