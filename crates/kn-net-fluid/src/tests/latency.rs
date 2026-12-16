//! Exact latency with a tank the network keeps as a store (the round 20 review, finding 1): a part whose fitting's
//! store changed is solved again, as every part is with latency off.

use kn_net_core::{Ctx, Domain, Element, Network, Node, Settings, stamp};
use kn_units::{CubicMeters, SquareMeters};

use super::hydraulic::DT;
use crate::{HYDRAULIC_OIL, Tank, Volume};

/// A linear restriction between two nodes, `q = G (p_a − p_b)`.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Leak {
    terminals: [Node; 2],
    g: f64,
}

impl Element<f64> for Leak {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let q = self.g * (stamp::at(v, 0) - stamp::at(v, 1));
        stamp::between(flows, jac, 2, (0, 1), q, self.g);
    }
}

/// A set draw out of a node, `q` m³/s.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct Draw {
    terminals: [Node; 1],
    q: f64,
}

impl Element<f64> for Draw {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn eval(&self, _: &Ctx, _: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        stamp::shunt(flows, jac, 1, 0, self.q, 0.0);
    }
}

/// Two parts on one 2 m² tank of 1 m³: A, a fitting and a 1e-9 m³/(s·Pa) restriction into a closed litre of oil, and
/// B, a fitting with a draw. Every part rests for 2 s, then B draws 1 L/s for 10 s. Returns the store's contents and
/// A's closed volume's pressure after every step, and the check's misses.
fn run(latency: bool, check: bool) -> (Vec<f64>, Vec<f64>, u64) {
    let oil = HYDRAULIC_OIL;
    let mut net = Network::<f64>::new(Settings { latency, check, ..Settings::default() });
    let store = net.add_store(1.0, 2.0);
    let (floor, capacity) = (SquareMeters::new(2.0), CubicMeters::new(2.0));
    let (a1, a2, b1) = (net.node(Domain::Hydraulic), net.node(Domain::Hydraulic), net.node(Domain::Hydraulic));
    let fitting = Tank::port(a1, store, &net, floor, capacity, oil);
    net.add(fitting);
    net.add(Leak { terminals: [a1, a2], g: 1e-9 });
    let closed = net.add(Volume::new(a2, CubicMeters::new(1e-3), oil));
    let fitting = Tank::port(b1, store, &net, floor, capacity, oil);
    net.add(fitting);
    let draw = net.add(Draw { terminals: [b1], q: 0.0 });
    let (mut contents, mut pressure) = (Vec::new(), Vec::new());
    for k in 0..(240 * 12) {
        if k == 240 * 2
            && let Some(d) = net.get_mut(draw)
        {
            d.q = 1e-3;
        }
        net.solve(DT).unwrap();
        net.commit();
        contents.push(net.store(store));
        pressure.push(net.get(closed).map_or(f64::NAN, |v| v.pressure().value()));
    }
    (contents, pressure, net.latency_misses())
}

/// With latency and without, the store's contents and A's pressure agree bit for bit after every step, the check off
/// as in a release build (with it on, a part changed unseen is solved after all), and with the check on it counts no
/// part changed unseen. A skipped while the head fell kept the old head at its fitting, which made oil
/// from nothing (the review's 2e-5 m³/s a fitting after 10 s at 5 L/s).
#[test]
fn a_part_on_a_store_another_part_draws_on_is_not_latent() {
    let (on, off) = (run(true, false), run(false, false));
    let checked = run(true, true).2;
    assert_eq!(checked, 0, "the check found {checked} parts changed unseen");
    for (k, ((c1, c0), (p1, p0))) in on.0.iter().zip(&off.0).zip(on.1.iter().zip(&off.1)).enumerate() {
        assert!(
            c1.to_bits() == c0.to_bits() && p1.to_bits() == p0.to_bits(),
            "step {k}: contents {c1} against {c0} m³, A's pressure {p1} against {p0} Pa"
        );
    }
    assert!(off.0.last().is_some_and(|&c| (c - 0.99).abs() < 1e-3), "the draw took {:?}", off.0.last());
}
