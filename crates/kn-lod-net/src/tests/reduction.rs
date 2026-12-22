//! LOD-08 (`lod-networks.md` §8): a network's interior reduced in place against its unreduced twin, returned exactly on
//! detach, and the validity band tripped by a fault.

use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_dc::{Battery, Resistor};
use kn_units::{Coulombs, Ohms, Seconds};

use crate::{MOST_DEGREE, Reduction};

const DT: Seconds = Seconds::new(1.0 / 60.0);
const SIDE: usize = 6;

/// A 12 V battery (10 mΩ) feeding a six-by-six mesh of 0.1 Ω links, each node shunted to the reference by 20 Ω, through
/// a 50 mΩ lead to one corner; a 2 Ω load hangs on the far corner, outside the mesh. Gives the network, the battery,
/// its terminal, the far corner, the mesh's nodes and the mesh's elements.
fn mesh() -> (Network<f64>, Handle<Battery>, Node, Node, Vec<Node>, Vec<usize>) {
    let mut net = Network::<f64>::default();
    let pos = net.node(Domain::Electric);
    let grid: Vec<Node> = (0..SIDE * SIDE).map(|_| net.node(Domain::Electric)).collect();
    let battery = net.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
    let mut elements = vec![net.add(Resistor::new(pos, grid[0], Ohms::new(0.05))).index()];
    for r in 0..SIDE {
        for c in 0..SIDE {
            let here = grid[r * SIDE + c];
            elements.push(net.add(Resistor::new(here, Node::REFERENCE, Ohms::new(20.0))).index());
            if c + 1 < SIDE {
                elements.push(net.add(Resistor::new(here, grid[r * SIDE + c + 1], Ohms::new(0.1))).index());
            }
            if r + 1 < SIDE {
                elements.push(net.add(Resistor::new(here, grid[(r + 1) * SIDE + c], Ohms::new(0.1))).index());
            }
        }
    }
    let far = grid[SIDE * SIDE - 1];
    let _load = net.add(Resistor::new(far, Node::REFERENCE, Ohms::new(2.0)));
    (net, battery, pos, far, grid, elements)
}

/// Reduced, the mesh's boundary (the battery's terminal and the loaded corner) and the battery's current match the
/// unreduced twin's to 1e-9 of their size step after step; a 50 mΩ fault on the far corner moves the boundary out of
/// a 2 % band; released, every mesh node's potential is the twin's to 1e-9, stays so once the mesh solves again, and
/// after it is taken again.
#[test]
fn a_reduced_interior_matches_its_twin_and_returns_exactly() {
    let ((mut net, battery, pos, far, grid, elements), (mut twin, twin_battery, ..)) = (mesh(), mesh());
    for n in [&mut net, &mut twin] {
        n.step(DT).unwrap();
    }
    let mut reduction = Reduction::attach(&mut net, &elements, MOST_DEGREE).unwrap();
    assert!(reduction.eliminated() >= SIDE * SIDE / 2, "eliminated {}", reduction.eliminated());
    let same = |a: f64, b: f64| (a - b).abs() <= 1e-9 * b.abs().max(1.0);
    let current = |n: &Network<f64>, h: Handle<Battery>| n.get(h).unwrap().current().value();
    for _ in 0..5 {
        net.step(DT).unwrap();
        twin.step(DT).unwrap();
        for node in [pos, far] {
            assert!(
                same(net.potential(node), twin.potential(node)),
                "boundary {} against {}",
                net.potential(node),
                twin.potential(node)
            );
        }
        assert!(same(current(&net, battery), current(&twin, twin_battery)));
    }
    assert!(reduction.holds(&net, 0.02), "a steady load stays in the band");
    for n in [&mut net, &mut twin] {
        let _fault = n.add(Resistor::new(far, Node::REFERENCE, Ohms::new(0.05)));
        n.step(DT).unwrap();
    }
    assert!(same(net.potential(far), twin.potential(far)), "the fault seen through the equivalent");
    assert!(!reduction.holds(&net, 0.02), "a fault leaves the band");
    reduction.release(&mut net);
    for &node in &grid {
        assert!(
            same(net.potential(node), twin.potential(node)),
            "restored {} against {}",
            net.potential(node),
            twin.potential(node)
        );
    }
    for n in [&mut net, &mut twin] {
        n.step(DT).unwrap();
    }
    for &node in &grid {
        assert!(same(net.potential(node), twin.potential(node)));
    }
    assert!(same(current(&net, battery), current(&twin, twin_battery)));
    // Taken again with the fault on it, and let go once more: one equivalent serves every time.
    let count = net.element_count();
    reduction.renew(&mut net).unwrap();
    for n in [&mut net, &mut twin] {
        n.step(DT).unwrap();
    }
    for (node, v) in reduction.interior(&net) {
        assert!(same(v, twin.potential(node)), "seen inside {v} against {}", twin.potential(node));
    }
    reduction.detach(&mut net);
    assert_eq!(net.element_count(), count);
}
