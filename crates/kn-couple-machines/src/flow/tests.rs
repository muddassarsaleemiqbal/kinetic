//! The power balances close: an engine's first law from its own books, and a synchronous machine's through the
//! network to the step's rounding.

use core::f64::consts::PI;

use kn_electric_machine::synchronous::{SyncMachine, SyncParams};
use kn_engine::engine::{Engine, Inputs};
use kn_math::Complex;
use kn_net_ac::Load;
use kn_net_core::{Domain, Network, Node};
use kn_units::{Radians, RadiansPerSecond, Seconds, VoltAmperes, Volts, Watts};

use super::*;
use crate::grid::GeneratorLink;
use crate::intake::tests::petrol_four;

const DT: Seconds = Seconds::new(1.0 / 240.0);
const OMEGA: f64 = 2.0 * PI * 50.0;

/// The 2.0 L petrol four held at 3,000 rpm at wide-open throttle: over a 2 s window after 4 s, the fuel's heat is the
/// brake work and the losses its books keep to within 1 % (MECH-05's first-law tolerance, `kn-engine`'s own check),
/// and the brake work is the shaft's `(τ − c ω) ω`.
#[test]
fn an_engines_balance_closes_on_its_first_law() {
    let omega = 3000.0 * PI / 30.0;
    let mut e = Engine::new(petrol_four(), 0.0, 101_325.0, 293.15, 363.15).unwrap();
    let mut theta = 0.0;
    let mut meter = EngineMeter::new(&e.books);
    for k in 0..240 * 6 {
        if k == 240 * 4 {
            meter = EngineMeter::new(&e.books);
        }
        let out = e.step(&Inputs::warm(theta, omega, DT.value(), 1.0));
        meter.record(&out, RadiansPerSecond::new(omega), DT);
        theta += omega * DT.value();
    }
    let b = meter.balance(&e.books);
    let losses: Vec<String> =
        Loss::ALL.iter().map(|&k| format!("{} {:.1}", k.name(), b.loss(k).value() / 1e3)).collect();
    println!(
        "petrol four, 3,000 rpm WOT: in {:.1} kW, brake {:.1} kW, lost [{}] kW, unaccounted {:.2} %",
        b.input.value() / 1e3,
        b.output.value() / 1e3,
        losses.join(", "),
        100.0 * b.residual()
    );
    assert!((meter.time().value() - 2.0).abs() < 1e-9);
    assert!(b.output.value() > 0.2 * b.input.value(), "brake {:?} of {:?}", b.output, b.input);
    assert!(b.residual().abs() < 0.01, "unaccounted {:.2} %", 100.0 * b.residual());
    assert_eq!(b.loss(Loss::Copper), Watts::ZERO);
}

/// AC-08's 100 kVA set on a 60 kW, 0.8 PF star load through the link, its shaft held at `slip` over the island's
/// reference speed for 2 s: the shaft's power in is what its terminals gave out plus its copper and its damper's slip
/// power, to the step's rounding, and what it gave out is what the load took. Held at synchronous speed its damper
/// takes nothing; slipping 1 % ahead, it takes the slip power.
#[test]
fn a_synchronous_machines_balance_closes_through_the_network() {
    let params = SyncParams {
        rating: VoltAmperes::new(100e3),
        line: Volts::new(400.0),
        poles: 4,
        rated: RadiansPerSecond::new(OMEGA),
        xd: 1.2,
        xq: 1.2,
        xd1: 0.25,
        xd2: 0.15,
        ra: 0.03,
        td0: Seconds::new(2.0),
        td0_2: Seconds::new(0.03),
        tq0_2: Seconds::new(0.05),
        damping: 2.0,
    };
    let v = 400.0 / libm::sqrt(3.0);
    for slip in [0.0, 0.01] {
        let mut net = Network::<Complex>::default();
        net.set_frequency(RadiansPerSecond::new(OMEGA));
        let bus = [net.node(Domain::Electric), net.node(Domain::Electric), net.node(Domain::Electric)];
        let load = net.add(Load::star(
            [bus[0], bus[1], bus[2], Node::REFERENCE],
            [Watts::new(20e3); 3],
            0.8,
            Volts::new(v),
            OMEGA,
        ));
        let mut machine = SyncMachine::new(params, 1.6);
        let mut link = GeneratorLink::new(&mut net, [bus[0], bus[1], bus[2], Node::REFERENCE]);
        let mut meter = MachineMeter::new();
        let (mut theta, mut angle, mut taken) = (0.0, 0.3 / 2.0, 0.0);
        let rate = (1.0 + slip) * OMEGA / 2.0;
        for _ in 0..240 * 2 {
            machine.set_motion(
                Radians::new(angle),
                RadiansPerSecond::new(rate),
                Radians::new(theta),
                RadiansPerSecond::new(OMEGA),
            );
            link.before(&mut net, &machine);
            net.step(DT).unwrap();
            let terminal = link.after(&net, &mut machine, 1.6, DT);
            meter.record(&machine, &terminal, RadiansPerSecond::new(rate), RadiansPerSecond::new(OMEGA), DT);
            taken += net.get(load).unwrap().powers().iter().map(|p| p.value()).sum::<f64>() * DT.value();
            theta += OMEGA * DT.value();
            angle += rate * DT.value();
        }
        let b = meter.balance();
        let taken = taken / 2.0;
        println!(
            "slip {slip}: shaft in {:.2} kW, out {:.2} kW (load took {:.2}), copper {:.3} kW, damper {:.3} kW, \
             unaccounted {:.2e} W",
            b.input.value() / 1e3,
            b.output.value() / 1e3,
            taken / 1e3,
            b.loss(Loss::Copper).value() / 1e3,
            b.loss(Loss::Damper).value() / 1e3,
            b.unaccounted().value()
        );
        assert!(b.unaccounted().value().abs() < 1e-6 * b.input.value().abs().max(1.0));
        assert!((b.output.value() - taken).abs() < 1e-6 * taken, "the load took what the terminals gave");
        assert!(b.loss(Loss::Copper).value() > 0.0);
        if slip == 0.0 {
            assert!(b.loss(Loss::Damper).value().abs() < 1e-9);
        } else {
            assert!(b.loss(Loss::Damper).value() > 0.0);
        }
    }
}
