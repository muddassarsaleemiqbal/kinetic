use kn_net_core::{Domain, Network, Node, Settings};
use kn_units::{CubicMeters, Meters, Newtons, Seconds, SquareMeters};

use crate::{HYDRAULIC_OIL, Master, Orifice, Volume};

/// A 4.45 cm² tandem of two 17 mm strokes, 2,000 N on its rod against 60 N of spring, on two circuits that give `C` each:
/// both come to `F / A`, the first piston `2 C p / A` in and what covers the ports. With the second circuit cut open,
/// its piston goes to the end of the bore and the first still has all of `F / A`; with the first, the pistons meet and the second has.
/// Let go, both circuits are open to the reservoir again and stand at its head.
#[test]
fn either_circuit_alone_has_all_of_the_foots_pressure_from_a_lower_pedal() {
    const GIVES: f64 = 4e-13;
    let (area, stroke, force) = (4.45e-4, 0.017, 2_000.0);
    let full = (force - 60.0) / area;
    let run = |cut: Option<usize>| {
        let mut net = Network::<f64>::new(Settings::default());
        let nodes = [0; 2].map(|_| net.node(Domain::Hydraulic));
        let master = Master::new(nodes, SquareMeters::new(area), [Meters::new(stroke); 2], Newtons::new(60.0));
        let master = net.add(master);
        for node in nodes {
            net.add(Volume::new(node, CubicMeters::new(GIVES * HYDRAULIC_OIL.bulk_modulus.value()), HYDRAULIC_OIL));
        }
        if let Some(k) = cut {
            net.add(Orifice::new(nodes[k], Node::REFERENCE, SquareMeters::new(4e-6), HYDRAULIC_OIL));
        }
        let mut go = |push: f64| {
            net.get_mut(master).unwrap().press(Newtons::new(push));
            for _ in 0..240 {
                net.step(Seconds::new(1.0 / 240.0)).unwrap();
            }
            let m = net.get(master).unwrap();
            (nodes.map(|n| net.potential(n)), m.moved().value(), m.is_down())
        };
        (go(force), go(0.0))
    };
    let close = |a: f64, b: f64, by: f64| (a / b - 1.0).abs() < by;
    let ((p, moved, down), (rest, back, _)) = run(None);
    assert!(close(p[0], full, 0.01) && close(p[1], full, 0.01) && !down, "{p:?}, {full} by hand");
    let hand = 2.0 * GIVES * full / area;
    assert!(moved > hand && moved < hand + 2.0 * 1.2e-3, "{moved} m, {hand} by hand");
    assert!(rest.iter().all(|p| (p - 1.5e3).abs() < 100.0) && back < 1e-6, "{rest:?}, {back}");
    for (cut, left) in [(0, 1), (1, 0)] {
        let ((p, moved, down), _) = run(Some(cut));
        assert!(close(p[left], full, 0.01) && p[cut].abs() < 1e4 && !down, "{cut} cut: {p:?}");
        assert!(moved > stroke + 0.5 * hand && moved < stroke + 0.5 * hand + 1.2e-3, "{cut} cut: {moved} m");
    }
}
