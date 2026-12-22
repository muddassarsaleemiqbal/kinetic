//! EM-07 (`machines-electric.md` §6.2): a starter's solenoid on a battery that sags.

use kn_net_core::{Domain, Network, Node};
use kn_units::{Coulombs, Ohms, Seconds};

use super::{Solenoid, SolenoidSpec};
use crate::{Battery, Resistor, Switch};

/// A full 12.7 V battery of `inner` Ω feeding a stalled starter of 10 mΩ through a solenoid, the key turned for 1 s and let
/// go, at `rate` steps a second: when its contacts closed and opened, s.
fn cranked(inner: f64, rate: u32) -> Vec<f64> {
    let mut net = Network::<f64>::default();
    let [battery, key, motor] = [0; 3].map(|_| net.node(Domain::Electric));
    net.add(Battery::lead_acid(battery, Node::REFERENCE, 6, Ohms::new(inner), Coulombs::from_amp_hours(90.0)));
    let turned = net.add(Switch::new(battery, key));
    let solenoid = net.add(Solenoid::new([battery, key, motor, Node::REFERENCE], SolenoidSpec::heavy()));
    net.add(Resistor::new(motor, Node::REFERENCE, Ohms::new(0.010)));
    let h = 1.0 / f64::from(rate);
    let (mut moved, mut was) = (Vec::new(), false);
    for k in 0..rate + rate / 4 {
        if let Some(s) = net.get_mut(turned) {
            s.closed = k < rate;
        }
        net.step(Seconds::new(h)).unwrap();
        let closed = net.get(solenoid).unwrap().closed();
        if closed != was {
            moved.push(f64::from(k + 1) * h);
        }
        was = closed;
    }
    moved
}

/// EM-07. A strong battery (4 mΩ) sags to 9 V under the stalled starter, above where the hold-in winding lets go: one
/// click as the key turns, within 25 ms, and one opening as it is let go. A weak one (15 mΩ) sags to 5 V: the
/// solenoid clicks on and off for as long as the key is held, its battery recovering each time. It clicks as
/// often as the same model at 24 kHz within 5 %, every 32 ms, and each click takes that within a step or so: the
/// plunger's own time, where a threshold on the voltage would flip it every step.
#[test]
fn em_07_a_solenoid_clicks_at_its_plungers_pace() {
    let strong = cranked(0.004, 240);
    println!("strong: {strong:.4?}");
    assert_eq!(strong.len(), 2, "one closing and one opening: {strong:?}");
    assert!(strong[0] < 0.025 && strong[1] > 1.0 && strong[1] < 1.05, "{strong:?}");
    let (weak, fine) = (cranked(0.015, 240), cranked(0.015, 24_000));
    let clicks = |moved: &[f64]| moved.windows(3).step_by(2).map(|w| w[2] - w[0]).collect::<Vec<_>>();
    let mean = |x: &[f64]| x.iter().sum::<f64>() / f64::from(u32::try_from(x.len()).unwrap());
    let (coarse, reference) = (clicks(&weak), mean(&clicks(&fine)));
    println!("weak: a click every {:.2} ms, reference {:.2}", 1e3 * mean(&coarse), 1e3 * reference);
    assert!(coarse.len() >= 20 && (mean(&coarse) / reference - 1.0).abs() < 0.05, "{coarse:?} against {reference}");
    assert!(coarse.iter().all(|c| (c - reference).abs() < 1.5 / 240.0), "{coarse:?} against {reference}");
}
