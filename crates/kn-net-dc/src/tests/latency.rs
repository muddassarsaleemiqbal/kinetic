//! Exact latency when the commit moves a skipped part (the round 20 review, finding 2): its steady elements commit
//! at its moved potentials, as every element does with latency off.

use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Domain, Element, Network, Node, PortMotion, Settings};
use kn_units::{Henries, Ohms, Radians, RadiansPerSecond, Seconds, VoltSecondsPerRadian};

use crate::{DcMotor, Resistor};

/// A stateless 12 V source behind 10 mΩ (Thévenin): its stamp never changes, so a part of it can be latent.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Source {
    terminals: [Node; 1],
}

impl Element<f64> for Source {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let g = 100.0;
        shunt(flows, jac, 1, 0, g * (at(v, 0) - 12.0), g);
    }

    fn steady(&self) -> bool {
        true
    }
}

const DT: Seconds = Seconds::new(1.0 / 240.0);

/// The source feeds a permanent-magnet motor (k = 0.05 V·s/rad, 0.2 Ω, 1 mH) through a 1 Ω resistor, its shaft
/// turning at 100 rad/s for 2 s, until the part is skipped. Then, for one step, the shaft is solved at 100 rad/s and
/// committed at a mean of 110 (a load coming on): the commit moves the part along its line. Returns the resistor's
/// committed current after that step and whether the part was skipped at its solve.
fn kick(latency: bool) -> (f64, bool) {
    let mut net = Network::<f64>::new(Settings { latency, check: false, ..Settings::default() });
    let (supply, motor_node) = (net.node(Domain::Electric), net.node(Domain::Electric));
    net.add(Source { terminals: [supply] });
    let r = net.add(Resistor::new(supply, motor_node, Ohms::new(1.0)));
    let k = VoltSecondsPerRadian::new(0.05);
    let motor = net.add(DcMotor::new(motor_node, Node::REFERENCE, k, Ohms::new(0.2), Henries::new(1e-3)));
    let turning = |rate: f64| PortMotion::Turning { angle: Radians::new(0.0), rate: RadiansPerSecond::new(rate) };
    for _ in 0..480 {
        net.set_motion(motor, turning(100.0));
        net.solve(DT).unwrap();
        net.set_motion(motor, turning(100.0));
        net.commit();
    }
    net.set_motion(motor, turning(100.0));
    net.solve(DT).unwrap();
    let skipped = net.skipped_parts() == 1;
    net.set_motion(motor, turning(110.0));
    net.commit();
    (net.get(r).unwrap().current().value(), skipped)
}

/// The resistor's committed current after the step whose commit moved the skipped part agrees with latency off's to
/// 1e-9 A; the 10 rad/s of motion moves it by about 0.4 A. Skipped, its commit kept the step before's current.
#[test]
fn a_skipped_part_the_commit_moves_commits_its_steady_elements() {
    let ((on, skipped), (off, _)) = (kick(true), kick(false));
    assert!(skipped, "the part was not skipped: the rig does not reach the case");
    assert!((on - off).abs() < 1e-9, "the resistor read {on} A with latency, {off} A without");
}

/// A conductance to the reference whose [`Element::stamp_key`] lies: the same key whatever its conductance.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Lying {
    terminals: [Node; 1],
    g: f64,
}

impl Element<f64> for Lying {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        shunt(flows, jac, 1, 0, self.g * at(v, 0), self.g);
    }

    fn steady(&self) -> bool {
        true
    }

    fn stamp_key(&self) -> Option<u64> {
        Some(0)
    }
}

/// The check (`Settings::check`) catches a part changed unseen whatever node the change is at (the round 20 review,
/// finding 3): the source feeds 1 Ω, then a 1 S conductance to the reference whose key lies. Once the part is latent
/// its conductance is changed by one part in 10¹⁵, a change at the second node alone, far below the first node's
/// rounding; compared by its largest scaled residual, the part read as unchanged.
#[test]
fn the_latency_check_catches_a_change_at_any_node() {
    let mut net = Network::<f64>::new(Settings { latency: true, check: true, ..Settings::default() });
    let (supply, mid) = (net.node(Domain::Electric), net.node(Domain::Electric));
    net.add(Source { terminals: [supply] });
    net.add(Resistor::new(supply, mid, Ohms::new(1.0)));
    let lying = net.add(Lying { terminals: [mid], g: 1.0 });
    for _ in 0..240 {
        net.step(DT).unwrap();
    }
    assert_eq!((net.skipped_parts(), net.latency_misses()), (1, 0), "the part was not latent");
    if let Some(l) = net.get_mut(lying) {
        l.g *= 1.0 + 1e-15;
    }
    net.step(DT).unwrap();
    assert_eq!(net.latency_misses(), 1, "the change at the second node was not seen");
}
